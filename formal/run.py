#!/usr/bin/env python3
"""Formal proofs with SymbiYosys.  The properties are bound to the files of src/, which stay as they are.

    python3 formal/run.py [name ...] [--src DIR] [--keep DIR]       all proofs, or some; --src takes the RTL from another place
    python3 formal/run.py --mutate [name ...] [-k text] [-j jobs]   changes the RTL and expects that a proof fails

For every proof: `prove` is k-induction, so it holds for any number of clocks, and `cover` shows that every situation it speaks about can be reached.
The tools are those of the OSS CAD Suite, on the PATH or in $OSS_CAD_SUITE.
"""
import argparse
import os
import re
import subprocess
import sys
import tempfile
from collections import Counter
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
SRC = os.path.join(ROOT, "src")
SUITE = os.environ.get("OSS_CAD_SUITE", os.path.expanduser("~/osscad/oss-cad-suite"))
TIMEOUT_S = int(os.environ.get("FORMAL_TIMEOUT", "1800"))


class Proof:
    def __init__(self, top, rtl, props, k=2, cover=20, params=None, fails=None, optional=False, define=""):
        self.top, self.rtl, self.props, self.k, self.cover = top, rtl, props, k, cover
        self.params, self.optional, self.define = params or {}, optional, define and f"-D {define}"
        self.fails = fails                     # a control: this assertion has to fail


CORE = ["proto_sync2.sv", "proto_fifo.sv", "proto_thread.sv", "proto_core.sv"]
OUTSIDE = {"proto_imem.sv", "proto_host_spi.sv", "proto_rst_sync.sv"}      # not in the core, or replaced; units that J6 to J8 add to it are taken along
BRIDGE = ["bridge_contract.sv", "bridge_reference.sv", "fifo_props.sv"]
PROOFS = {
    **{f"fifo_{2 ** a}": Proof("proto_fifo", ["proto_fifo.sv"], ["fifo_props.sv"], cover=2 ** (a + 1) + 6, params={"AW": a}, define="FIFO_ALONE") for a in (1, 2, 3, 4)},
    "timer": Proof("proto_thread", ["proto_thread.sv"], ["timer_props.sv"], cover=16),
    "handshake": Proof("proto_thread", ["proto_thread.sv"], ["handshake_props.sv"], cover=10),
    "host": Proof("proto_host_spi", ["proto_host_spi.sv"], ["host_props.sv"], cover=44),
    "core": Proof("proto_core", CORE, ["core_env.sv", "fifo_props.sv", "handshake_props.sv", "timer_props.sv"], cover=24, define="IN_CORE"),
    "dpll": Proof("proto_dpll", ["proto_dpll.sv"], ["dpll_props.sv"], cover=24, optional=True),
    **{f"bridge_ref{r}": Proof("bridge_reference", ["proto_fifo.sv"], BRIDGE, cover=24, params={"REG": r}) for r in (0, 1)},
    # controls: these have to fail, and at this assertion
    **{f"bridge_bug{b}": Proof("bridge_reference", ["proto_fifo.sv"], BRIDGE, cover=24, params={"BUG": b}, fails=f"u_contract.{a}")
       for b, a in ((1, "a_host"), (2, "a_push"), (3, "a_held"), (4, "a_progress"))},
}


def sby(p, mode, src, work, props=None):
    """(verdict, detail) of one SymbiYosys run: PASS, FAIL or something else, which is never evidence."""
    rtl = p.rtl + [f for f in sorted(os.listdir(src)) if p.top == "proto_core" and f.endswith(".sv") and f not in OUTSIDE | set(p.rtl)]
    files = [os.path.join(src, f) for f in rtl] + [os.path.join(HERE, f) for f in ["sva.svh", "any_value.sv", *(props or p.props)]]
    depth = p.k if mode == "prove" else p.cover
    params = " ".join(f"-G {k}={v}" for k, v in p.params.items())
    names = " ".join(os.path.basename(f) for f in files if not f.endswith(".svh"))
    text = "\n".join(["[options]", f"mode {mode}", f"depth {depth}", f"timeout {TIMEOUT_S}", "[engines]", "smtbmc yices",
                      "[script]", f"read_slang {p.define} --top {p.top} {params} {names}", "chtype -map any_value $anyseq", f"prep -flatten -top {p.top}", "check -assert", "[files]", *files, ""])
    os.makedirs(work, exist_ok=True)
    cfg = os.path.join(work, f"{mode}.sby")
    with open(cfg, "w", encoding="utf-8") as f:
        f.write(text)
    env = dict(os.environ, PATH=os.path.join(SUITE, "bin") + os.pathsep + os.environ["PATH"])
    try:
        r = subprocess.run(["sby", "-f", cfg, "-d", os.path.join(work, mode)], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, errors="replace",
                           env=env, timeout=TIMEOUT_S + 60)
    except subprocess.TimeoutExpired:
        return "TIMEOUT", ""
    m = re.search(r"DONE \((\w+)", r.stdout)
    failed = re.findall(r"(?:Assert failed in|Unreached cover statement (?:in|at)|unreached cover \w+ (?:in|at)) .*", r.stdout)
    unreached = re.findall(r"[Uu]nreached cover.*", r.stdout)
    errors = re.findall(r".*(?:ERROR|error:).*", r.stdout)
    return m[1] if m else "ERROR", " / ".join(dict.fromkeys(failed + unreached + errors))[:700]


def prove(name, src, base):
    p = PROOFS[name]
    if p.optional and not os.path.exists(os.path.join(src, p.rtl[0])):
        return name, None, f"skipped: {p.rtl[0]} is not in {os.path.relpath(src, ROOT)}"
    verdict, detail = sby(p, "bmc" if p.fails else "prove", src, os.path.join(base, name))
    if p.fails:
        ok = verdict == "FAIL" and p.fails in detail
        return name, ok, f"control, has to fail at {p.fails}: {verdict} {detail}"
    if verdict != "PASS":
        return name, False, f"prove: {verdict} {detail}"
    verdict, detail = sby(p, "cover", src, os.path.join(base, name))
    return name, verdict == "PASS", "proven, all covers reached" if verdict == "PASS" else f"proven, but cover: {verdict} {detail}"


# ------------------------------------------------------------------ do the proofs notice a change?  The changes are those of tb/mutation_test.py.
JUDGES = {"proto_fifo.sv": ["fifo_8"], "proto_dpll.sv": ["dpll"], "proto_thread.sv": ["timer", "handshake"]}
# proto_thread.sv: only the lines that these two proofs are about, not the decoder of the pins or the CRC
SCOPE = {"proto_thread.sv": r"\b(expire|ticks|avail|t_first|t_acc|t_lost|tcnt|tacc|tick|consume|restart|resync|tclr|ff_ready|ff_go|tx_pop|rx_push|rx_data|rxovf|overrun)\b"}


def mutate(src, names, text_filter, jobs):
    sys.path.insert(0, os.path.join(ROOT, "tb"))
    import mutation_test as mt
    mt.SRC = src
    work = []
    for file in JUDGES:
        if os.path.exists(os.path.join(src, file)) and (not names or set(names) & set(JUDGES[file])):
            for n, what, text in mt.mutants(file):
                line = re.sub(r"//.*", "", text.split("\n")[n - 1])
                if text_filter in what and re.search(SCOPE.get(file, ""), line):
                    work.append((file, n, what, text))

    def one(job):
        file, n, what, text = job
        with tempfile.TemporaryDirectory(prefix="fmut_") as d:
            os.makedirs(os.path.join(d, "src"))
            with open(os.path.join(d, "src", file), "w", encoding="utf-8") as f:
                f.write(text)
            verdicts = []
            for name in JUDGES[file]:
                where = os.path.join(d, "src"), os.path.join(d, name)
                v, detail = sby(PROOFS[name], "prove", *where)
                if v == "UNKNOWN":             # the induction fails, so the proof is gone; is there also a way from reset to a violation?
                    v = sby(PROOFS[name], "bmc", *where)[0]
                    if v == "PASS":
                        return job, "proof lost, no counterexample", f"{name}, {PROOFS[name].cover} clocks: {detail}"
                if v == "FAIL":
                    return job, "counterexample", name
                verdicts.append(v)
            return job, "missed" if set(verdicts) == {"PASS"} else "not compiled", str(verdicts)
    count = Counter()
    with ThreadPoolExecutor(jobs) as pool:
        for (file, n, what, _), verdict, detail in pool.map(one, work):
            count[file, verdict] += 1
            if verdict != "counterexample":
                print(f"{verdict.upper()} {file}:{n}: {what} {detail if verdict != 'missed' else ''}", flush=True)
    for (file, verdict), k in sorted(count.items()):
        print(f"{file}: {k} {verdict}")
    return 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("names", nargs="*", metavar="name", help=", ".join(PROOFS))
    ap.add_argument("--src", default=SRC)
    ap.add_argument("--keep", help="leave logs and traces in this directory")
    ap.add_argument("--mutate", action="store_true")
    ap.add_argument("-k", default="")
    ap.add_argument("-j", type=int, default=max(os.cpu_count() // 3, 1))
    a = ap.parse_args()
    src = os.path.abspath(a.src)
    unknown = set(a.names) - set(PROOFS)
    if unknown:
        ap.error(f"no such proof: {', '.join(sorted(unknown))}")
    if a.mutate:
        return mutate(src, a.names, a.k, a.j)
    with tempfile.TemporaryDirectory(prefix="formal_") as tmp:
        with ThreadPoolExecutor(a.j) as pool:
            results = list(pool.map(lambda n: prove(n, src, os.path.abspath(a.keep) if a.keep else tmp), a.names or PROOFS))
    for name, ok, text in results:
        print(f"{'skip' if ok is None else 'ok  ' if ok else 'FAIL'} {name}: {text}")
    bad = sum(ok is False for _, ok, _ in results)
    print(f"{sum(bool(ok) for _, ok, _ in results)} passed, {bad} failed, {sum(ok is None for _, ok, _ in results)} skipped")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
