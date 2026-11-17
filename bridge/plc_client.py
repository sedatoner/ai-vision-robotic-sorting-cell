"""Thin async OPC UA client for the CODESYS PLC (short tag names).

Tags are addressed with the short names from docs/tag_list.md, for example
``Cell.Status.State``. The client

* builds the CODESYS node id ``ns=<i>;s=<node_prefix><tag>``. The namespace
  index ``i`` is found at connect time by probing a known tag, so it is not
  hard-coded.
* caches the OPC UA data type of every node, so a Python ``int`` is written as
  INT (Int16) or DINT (Int32) as the PLC expects.
* writes values without timestamps. The CODESYS server rejects writes that
  carry a SourceTimestamp.
* uses a signed and encrypted channel (``security_policy`` /
  ``security_mode`` in config.yaml). On the first connect it creates a
  self-signed client certificate. CODESYS quarantines unknown clients, so this
  certificate has to be trusted once in the CODESYS Security Screen.
"""

from __future__ import annotations

import logging
import os
import socket
from pathlib import Path
from typing import Any, Callable

from asyncua import Client, Node, ua
from asyncua.crypto import security_policies
from asyncua.crypto.cert_gen import setup_self_signed_certificate
from cryptography.x509.oid import ExtendedKeyUsageOID

log = logging.getLogger("plc_client")

PROBE_TAG = "Cell.Status.State"
REPO_ROOT = Path(__file__).resolve().parents[1]


class PlcClient:
    """Connect, read and write PLC tags by short name."""

    def __init__(self, opcua_cfg: dict[str, Any]) -> None:
        self.cfg = opcua_cfg
        self.client = Client(url=opcua_cfg["endpoint"], timeout=opcua_cfg.get("timeout_s", 4.0))
        username = opcua_cfg.get("username")
        password = os.environ.get(opcua_cfg.get("password_env", ""), "")
        if username:
            if not password:
                log.warning("Environment variable %s is not set in this terminal: the PLC "
                            "login will fail (BadIdentityTokenInvalid). PowerShell: "
                            "$env:%s = \"...\"", opcua_cfg.get("password_env"),
                            opcua_cfg.get("password_env"))
            self.client.set_user(username)
            self.client.set_password(password)
        self.namespace_index: int | None = None
        self._nodes: dict[str, Node] = {}
        self._types: dict[str, ua.VariantType] = {}

    async def __aenter__(self) -> "PlcClient":
        await self.connect()
        return self

    async def __aexit__(self, *exc: object) -> None:
        await self.disconnect()

    async def _setup_security(self) -> None:
        policy_name = self.cfg.get("security_policy", "None")
        if policy_name == "None":
            return
        cert = REPO_ROOT / self.cfg["client_cert"]
        key = REPO_ROOT / self.cfg["client_key"]
        cert.parent.mkdir(parents=True, exist_ok=True)
        app_uri = self.cfg["application_uri"]
        await setup_self_signed_certificate(
            key, cert, app_uri, socket.gethostname(), [ExtendedKeyUsageOID.CLIENT_AUTH],
            {"commonName": "SortingCellBridge", "organizationName": "SortingCell"})
        self.client.application_uri = app_uri
        policy = getattr(security_policies, f"SecurityPolicy{policy_name}")
        mode = getattr(ua.MessageSecurityMode, self.cfg.get("security_mode", "SignAndEncrypt"))
        await self.client.set_security(policy, str(cert), str(key), mode=mode)

    async def connect(self) -> None:
        await self._setup_security()
        await self.client.connect()
        self.namespace_index = await self._find_namespace()
        log.info("Connected to %s (namespace index %d)", self.cfg["endpoint"], self.namespace_index)

    async def disconnect(self) -> None:
        await self.client.disconnect()

    def node_id(self, tag: str, namespace_index: int | None = None) -> str:
        ns = self.namespace_index if namespace_index is None else namespace_index
        return f"ns={ns};s={self.cfg['node_prefix']}{tag}"

    async def _find_namespace(self) -> int:
        namespaces = await self.client.get_namespace_array()
        for index in range(1, len(namespaces)):
            try:
                await self.client.get_node(self.node_id(PROBE_TAG, index)).read_value()
                return index
            except ua.UaError:
                continue
        raise RuntimeError(f"Tag {PROBE_TAG} not found in any namespace - is the PLC "
                           "application running and the Symbol Configuration downloaded?")

    def node(self, tag: str) -> Node:
        if tag not in self._nodes:
            self._nodes[tag] = self.client.get_node(self.node_id(tag))
        return self._nodes[tag]

    async def read(self, tag: str) -> Any:
        return await self.node(tag).read_value()

    async def write(self, tag: str, value: Any) -> None:
        node = self.node(tag)
        if tag not in self._types:
            self._types[tag] = await node.read_data_type_as_variant_type()
        variant_type = self._types[tag]
        if variant_type in (ua.VariantType.Float, ua.VariantType.Double):
            value = float(value)
        await node.write_attribute(ua.AttributeIds.Value,
                                   ua.DataValue(ua.Variant(value, variant_type)))

    async def write_many(self, values: dict[str, Any]) -> None:
        """Write several tags in the given order."""
        for tag, value in values.items():
            await self.write(tag, value)

    async def subscribe(self, tags: tuple[str, ...], callback: Callable[[str, Any], None],
                        period_ms: int = 50) -> Any:
        """Call ``callback(tag, value)`` whenever one of *tags* changes."""
        nodes = [self.node(tag) for tag in tags]
        tag_of = {node.nodeid: tag for node, tag in zip(nodes, tags)}

        class _Handler:
            def datachange_notification(self, node: Node, val: Any, data: Any) -> None:
                callback(tag_of.get(node.nodeid, str(node.nodeid)), val)

        subscription = await self.client.create_subscription(period_ms, _Handler())
        await subscription.subscribe_data_change(nodes)
        return subscription
