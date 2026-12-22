#!/usr/bin/env python3
"""ghidra.py: the firmware's ARM binaries in a headless Ghidra project.

ghidra.py import BIN...              import and analyze (work/ghidra, once each)
ghidra.py BIN funcs REGEX            functions whose name matches
ghidra.py BIN decomp NAME|0xADDR...  decompile (name regex, or an address inside)
ghidra.py BIN callers REGEX          callers of the matching functions, with
                                     their lines that call it
ghidra.py BIN scalar N...            functions with an instruction using N
                                     (a message id, a struct size)
ghidra.py BIN strings REGEX          functions referencing a matching string

BIN is a path to import, or the file name once imported (e.g. device). Needs
Ghidra, a JDK and pyghidra: set GHIDRA_INSTALL_DIR, and JAVA_HOME unless
java is on PATH. If pyghidra isn't importable here, set GHIDRA_VENV to a venv
that has it; the script re-runs itself with that venv's python.
Ghidra's own output goes to work/ghidra/stderr.log.
"""

import atexit
import os
import re
import shutil
import subprocess
import sys
import tempfile
import traceback
from pathlib import Path

if "GHIDRA_INSTALL_DIR" not in os.environ:
    sys.exit("set GHIDRA_INSTALL_DIR to a Ghidra install")
try:
    import pyghidra
except ModuleNotFoundError:
    # Not the Ghidra venv's python: run again with it.
    if "GHIDRA_VENV" not in os.environ:
        sys.exit("pyghidra not found (set GHIDRA_VENV to a venv that has it)")
    venv = Path(os.environ["GHIDRA_VENV"]) / "bin" / "python"
    if not venv.exists():
        sys.exit(f"no python in GHIDRA_VENV ({venv})")
    os.execv(venv, [str(venv), "-I", __file__, *sys.argv[1:]])

PROJECT = Path(__file__).resolve().parent.parent / "work" / "ghidra"
NAME = "reolink"


def import_all(paths):
    PROJECT.mkdir(parents=True, exist_ok=True)
    project = pyghidra.open_project(str(PROJECT), NAME, create=True)
    try:
        for p in paths:
            name = Path(p).name
            if project.getProjectData().getFile("/" + name) is not None:
                print(f"{name}: already imported")
                continue
            print(f"{name}: importing and analyzing...", flush=True)
            loader = (
                pyghidra.program_loader().project(project).source(str(p)).name(name)
            )
            with loader.load() as results:
                results.save(pyghidra.task_monitor())
            with pyghidra.program_context(project, "/" + name) as program:
                # Handlers reached only through pointer tables (cgiserver's
                # commands, the bus callbacks) need the aggressive finder.
                with pyghidra.transaction(program):
                    pyghidra.analysis_properties(program).setBoolean(
                        "ARM Aggressive Instruction Finder", True
                    )
                pyghidra.analyze(program)
                program.save("analyzed", pyghidra.task_monitor())
                n = program.getFunctionManager().getFunctionCount()
                print(f"{name}: {n} functions")
    finally:
        project.close()


def query(prog, cmd, args):
    from ghidra.app.decompiler import DecompInterface
    from ghidra.program.model.scalar import Scalar
    from ghidra.util.task import TaskMonitor

    # Queries read a throwaway copy (a reflink on btrfs), so several can run
    # at once and alongside an import; Ghidra locks a project per process.
    tmp = Path(tempfile.mkdtemp(prefix="ghidra-q-"))
    atexit.register(shutil.rmtree, tmp, ignore_errors=True)
    for f in (f"{NAME}.gpr", f"{NAME}.rep"):
        subprocess.run(
            ["cp", "-r", "--reflink=auto", str(PROJECT / f), str(tmp)], check=True
        )
    project = pyghidra.open_project(str(tmp), NAME)
    with pyghidra.program_context(project, "/" + Path(prog).name) as program:
        fm = program.getFunctionManager()
        listing = program.getListing()
        dec = DecompInterface()
        dec.openProgram(program)

        def decompile(f):
            r = dec.decompileFunction(f, 120, TaskMonitor.DUMMY)
            if r and r.decompileCompleted():
                return r.getDecompiledFunction().getC()
            return f"/* decompile failed: {f} */"

        def matching(rx):
            r = re.compile(rx)
            return [f for f in fm.getFunctions(True) if r.search(f.getName(True))]

        def at(a):
            return fm.getFunctionContaining(program.getAddressFactory().getAddress(a))

        if cmd == "funcs":
            for f in matching(args[0]):
                print(f.getEntryPoint(), f.getName(True))
        elif cmd == "decomp":
            for a in args:
                for f in [at(a)] if a.startswith("0x") else matching(a):
                    print(f"// ==== {f.getName(True)} @ {f.getEntryPoint()}")
                    print(decompile(f))
        elif cmd == "callers":
            for target in matching(args[0]):
                callers = set(target.getCallingFunctions(TaskMonitor.DUMMY))
                short = target.getName()
                print(f"## {target.getName(True)}: {len(callers)} callers")
                for c in sorted(callers, key=lambda f: f.getName(True)):
                    print(f"  {c.getName(True)} @ {c.getEntryPoint()}")
                    for line in decompile(c).splitlines():
                        if short in line and not line.strip().startswith("//"):
                            print("      ", line.strip()[:220])
        elif cmd == "scalar":
            wanted = {int(a, 0) for a in args}
            hits = {}
            for ins in listing.getInstructions(True):
                for i in range(ins.getNumOperands()):
                    for o in ins.getOpObjects(i):
                        if isinstance(o, Scalar) and o.getUnsignedValue() in wanted:
                            f = fm.getFunctionContaining(ins.getAddress())
                            key = (
                                f"{f.getName(True)} @ {f.getEntryPoint()}" if f else "?"
                            )
                            hits.setdefault(key, []).append(f"{ins.getAddress()} {ins}")
            for k, v in sorted(hits.items()):
                print(k)
                for line in v[:6]:
                    print("   ", line)
        elif cmd == "strings":
            rx = re.compile(args[0])
            refs = program.getReferenceManager()
            for d in listing.getDefinedData(True):
                v = d.getValue()
                if not isinstance(v, str) or not rx.search(v):
                    continue
                users = set()
                for r in refs.getReferencesTo(d.getAddress()):
                    # ARM loads a string's address from a literal pool: follow
                    # the pool entry to the code that loads it.
                    froms = [r.getFromAddress()]
                    if fm.getFunctionContaining(froms[0]) is None:
                        froms += [
                            x.getFromAddress() for x in refs.getReferencesTo(froms[0])
                        ]
                    for a in froms:
                        f = fm.getFunctionContaining(a)
                        if f:
                            users.add(f"{f.getName(True)} @ {f.getEntryPoint()}")
                    if not users:
                        users.add(str(froms[0]))
                print(f"{d.getAddress()} {v!r}: {', '.join(sorted(users)) or '-'}")
        else:
            sys.exit(__doc__)
        dec.dispose()


def main():
    cmds = ("funcs", "decomp", "callers", "scalar", "strings")
    if len(sys.argv) < 3 or (sys.argv[1] != "import" and sys.argv[2] not in cmds):
        sys.exit(__doc__)
    # pyghidra under Python 3.15 prints hundreds of harmless JPype
    # "property customizations" tracebacks to stderr: keep them in a log and
    # show only this script's own errors.
    PROJECT.mkdir(parents=True, exist_ok=True)
    real = os.fdopen(os.dup(2), "w")
    with open(PROJECT / "stderr.log", "w") as log:
        os.dup2(log.fileno(), 2)
        try:
            pyghidra.start()
            if sys.argv[1] == "import":
                import_all(sys.argv[2:])
            else:
                query(sys.argv[1], sys.argv[2], sys.argv[3:])
        except Exception:  # noqa: BLE001 - shown on the real stderr
            traceback.print_exc(file=real)
            real.write(f"(Ghidra's own output: {PROJECT / 'stderr.log'})\n")
            sys.exit(1)


if __name__ == "__main__":
    main()
