# -*- coding: utf-8 -*-
"""Import the PLC sources (plc/src/*.st) into the open CODESYS project.

Run inside CODESYS (IronPython 2.7):  Tools > Scripting > Execute Script File...
with a "Standard project" (device: CODESYS Control Win V3 x64) open.

The .st files in the repository are the single source of truth. Running this
script again updates every object, so the workflow is: edit .st -> run script
-> build -> download. What it does:

1. creates or updates DUTs, GVLs, function blocks and programs,
2. adds PRG_Main to MainTask and sets the task interval,
3. adds a Symbol Configuration with "Support OPC UA features",
4. builds the application and prints errors/warnings,
5. exports everything as PLCopenXML to plc/export/SortingCell.xml.

Kind of each file (taken from its first keyword after the comments):
    TYPE ...           -> DUT (structure)
    VAR_GLOBAL ...     -> GVL, named after the file
    FUNCTION_BLOCK x   -> function block
    PROGRAM x          -> program
"""
from __future__ import print_function

import io
import os
import re

from scriptengine import *  # noqa: F401,F403  (provided by CODESYS)

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
SRC_DIR = os.path.normpath(os.path.join(SCRIPT_DIR, "..", "src"))
EXPORT_DIR = os.path.normpath(os.path.join(SCRIPT_DIR, "..", "export"))
EXPORT_FILE = os.path.join(EXPORT_DIR, "SortingCell.xml")

MAIN_PROGRAM = "PRG_Main"
TASK_NAME = "MainTask"
TASK_INTERVAL_MS = "10"

COMMENT_RE = re.compile(r"\(\*.*?\*\)", re.S)
KEYWORD_RE = re.compile(r"^\s*(?:\{[^}]*\}\s*)*(TYPE|VAR_GLOBAL|FUNCTION_BLOCK|PROGRAM|FUNCTION)\b\s*(\w*)",
                        re.M)
END_RE = re.compile(r"^\s*END_(PROGRAM|FUNCTION_BLOCK|FUNCTION)\s*$", re.M)
# creation order: types first, then globals, then code
ORDER = {"TYPE": 0, "VAR_GLOBAL": 1, "FUNCTION": 2, "FUNCTION_BLOCK": 3, "PROGRAM": 4}


def read_source(path):
    with io.open(path, "r", encoding="utf-8") as handle:
        return handle.read().replace("\r\n", "\n")


def classify(path, text):
    """Return (kind, object name) for one source file."""
    match = KEYWORD_RE.search(COMMENT_RE.sub("", text))
    if not match:
        raise ValueError("%s: no TYPE / VAR_GLOBAL / FUNCTION_BLOCK / PROGRAM found" % path)
    kind, name = match.group(1), match.group(2)
    if kind == "VAR_GLOBAL" or not name:
        name = os.path.splitext(os.path.basename(path))[0]
    return kind, name


def split_pou(text):
    """Split a full IEC POU text into (declaration, implementation).

    Declaration = everything up to the last END_VAR; implementation = the
    body without the closing END_PROGRAM / END_FUNCTION_BLOCK line.
    """
    lines = text.split("\n")
    last_end_var = max(i for i, line in enumerate(lines) if line.strip() == "END_VAR")
    declaration = "\n".join(lines[:last_end_var + 1])
    body = "\n".join(lines[last_end_var + 1:])
    ends = list(END_RE.finditer(body))
    if ends:
        body = body[:ends[-1].start()]
    return declaration, body.strip("\n") + "\n"


def find_object(app, name):
    """Find the POU/DUT/GVL called *name*.

    A recursive search also returns other objects with the same name, e.g. the
    "PRG_Main" call entry under MainTask, which has no text. Keep only objects
    with a textual declaration.
    """
    found = [obj for obj in app.find(name, True)
             if getattr(obj, "has_textual_declaration", False)]
    return found[0] if found else None


def upsert(app, kind, name, text):
    """Create the object if needed and replace its text."""
    obj = find_object(app, name)
    created = obj is None
    if kind == "TYPE":
        if created:
            obj = app.create_dut(name, DutType.Structure)
        obj.textual_declaration.replace(text)
    elif kind == "VAR_GLOBAL":
        if created:
            obj = app.create_gvl(name)
        obj.textual_declaration.replace(text)
    else:
        if created:
            pou_type = {"PROGRAM": PouType.Program,
                        "FUNCTION_BLOCK": PouType.FunctionBlock}.get(kind)
            if pou_type is None:
                raise ValueError("%s: FUNCTION is not supported by this script" % name)
            obj = app.create_pou(name=name, type=pou_type)
        declaration, implementation = split_pou(text)
        obj.textual_declaration.replace(declaration)
        obj.textual_implementation.replace(implementation)
    print("  %-8s %-22s %s" % ("created" if created else "updated", name, kind))
    return obj


def configure_task(proj):
    tasks = proj.find(TASK_NAME, True)
    if not tasks:
        print("WARNING: task '%s' not found - add %s to a task manually" % (TASK_NAME, MAIN_PROGRAM))
        return
    task = tasks[0]
    names = [getattr(p, "name", str(p)) for p in task.pous]
    if not any(MAIN_PROGRAM in n for n in names):
        task.pous.add(MAIN_PROGRAM)
        print("  %s added to %s" % (MAIN_PROGRAM, TASK_NAME))
    task.interval = TASK_INTERVAL_MS
    task.interval_unit = "ms"
    print("  %s interval = %s ms" % (TASK_NAME, TASK_INTERVAL_MS))


def configure_symbols(app):
    for child in app.get_children(False):
        if getattr(child, "is_symbol_config", False):
            child.content_feature_flags = (child.content_feature_flags
                                           | SymbolConfigContentFeatureFlags.SupportOPCUA)
            print("  Symbol Configuration found, OPC UA support enabled")
            return
    try:
        app.create_symbol_config(False, True, None)
        print("  Symbol Configuration created (OPC UA support on)")
    except Exception as error:  # noqa: BLE001
        print("WARNING: could not create the Symbol Configuration (%s)." % error)
        print("         Add it by hand: right-click Application > Add Object > Symbol Configuration,")
        print("         tick 'Support OPC UA features'.")


def build_and_report(app):
    app.build()
    errors, warnings = 0, 0
    for message in system.get_message_objects():
        severity = getattr(message, "severity", None)
        text = getattr(message, "text", str(message))
        if severity in (Severity.Error, Severity.FatalError):
            errors += 1
            print("  ERROR:   %s" % text)
        elif severity == Severity.Warning:
            warnings += 1
            print("  warning: %s" % text)
    print("Build finished: %d error(s), %d warning(s)" % (errors, warnings))
    return errors


def main():
    proj = projects.primary
    if proj is None:
        raise RuntimeError("Open the CODESYS project first")
    app = proj.active_application
    print("Importing from %s" % SRC_DIR)

    sources = []
    for file_name in sorted(os.listdir(SRC_DIR)):
        if file_name.lower().endswith(".st"):
            path = os.path.join(SRC_DIR, file_name)
            text = read_source(path)
            kind, name = classify(path, text)
            sources.append((ORDER[kind], name, kind, text))
    sources.sort()

    objects = [upsert(app, kind, name, text) for _, name, kind, text in sources]
    configure_task(proj)
    configure_symbols(app)
    errors = build_and_report(app)

    if not os.path.isdir(EXPORT_DIR):
        os.makedirs(EXPORT_DIR)
    proj.export_xml(objects, path=EXPORT_FILE, recursive=True, declarations_as_plaintext=True)
    print("PLCopenXML exported to %s" % EXPORT_FILE)
    print("Done." if errors == 0 else "Done - fix the errors above, then run the script again.")


main()
