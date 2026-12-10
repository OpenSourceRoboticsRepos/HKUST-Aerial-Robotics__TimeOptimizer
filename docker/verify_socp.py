#!/usr/bin/env python3
"""Re-solve the SOCP dumped by the MOSEK shim (TIMEOPT_SOCP_DUMP) independently with
Clarabel (Python), ECOS (Python) and SCS, and compare with the solution used by the demo.

Dump format (ECOS standard form):  min c'x  s.t. Ax=b, h-Gx in R+^l x Q^q1 x ... x Q^qN
"""
import sys
import numpy as np
import scipy.sparse as sp


def load(path):
    with open(path) as f:
        n, m, p, l, nc = map(int, f.readline().split())
        q = [int(v) for v in f.readline().split()]
        c = np.array(f.readline().split(), float)
        h = np.array(f.readline().split(), float)
        b = np.array(f.readline().split(), float)
        nG = int(f.readline())
        G = np.array([f.readline().split() for _ in range(nG)], float).reshape(-1, 3)
        nA = int(f.readline())
        A = np.array([f.readline().split() for _ in range(nA)], float).reshape(-1, 3)
        x = np.array(f.readline().split(), float)
        obj, flag = f.readline().split()
    G = sp.csc_matrix((G[:, 2], (G[:, 0].astype(int), G[:, 1].astype(int))), shape=(m, n))
    A = sp.csc_matrix((A[:, 2], (A[:, 0].astype(int), A[:, 1].astype(int))), shape=(p, n))
    return dict(n=n, m=m, p=p, l=l, q=q, c=c, h=h, b=b, G=G, A=A, x=x, obj=float(obj), flag=int(flag))


def residuals(P, x):
    eq = np.abs(P["A"] @ x - P["b"]).max() if P["p"] else 0.0
    s = P["h"] - P["G"] @ x
    lin = max(0.0, -s[:P["l"]].min()) if P["l"] else 0.0
    k, soc = P["l"], 0.0
    for d in P["q"]:
        blk = s[k:k + d]
        soc = max(soc, np.linalg.norm(blk[1:]) - blk[0])
        k += d
    return eq, lin, soc


def main(path):
    P = load(path)
    print(f"[verify] SOCP: n={P['n']} vars, {P['p']} equalities, {P['l']} linear inequalities, "
          f"{len(P['q'])} second-order cones (sizes {sorted(set(P['q']))})")
    REF = "shim solution (used by demo)"
    res = {REF: (P["obj"], P["x"])}

    import clarabel
    Aall = sp.vstack([P["A"], P["G"]]).tocsc()
    ball = np.concatenate([P["b"], P["h"]])
    cones = [clarabel.ZeroConeT(P["p"]), clarabel.NonnegativeConeT(P["l"])] + \
            [clarabel.SecondOrderConeT(d) for d in P["q"]]
    st = clarabel.DefaultSettings()
    st.verbose = False
    st.tol_gap_abs = st.tol_gap_rel = st.tol_feas = 1e-10
    sol = clarabel.DefaultSolver(sp.csc_matrix((P["n"], P["n"])), P["c"], Aall, ball, cones, st).solve()
    print(f"[verify] Clarabel {clarabel.__version__}: status={sol.status}")
    res[f"Clarabel {clarabel.__version__}"] = (float(P["c"] @ np.array(sol.x)), np.array(sol.x))

    import ecos
    e = ecos.solve(P["c"], P["G"], P["h"], dict(l=P["l"], q=P["q"]), P["A"], P["b"], verbose=False, max_iters=500)
    print(f"[verify] ECOS {ecos.__version__}: exitFlag={e['info']['exitFlag']} ({e['info']['infostring']}) "
          f"iters={e['info']['iter']} primal-dual gap={e['info']['gap']:.1e}")
    res[f"ECOS {ecos.__version__}"] = (float(P["c"] @ e["x"]), e["x"])

    import scs
    data = dict(A=Aall, b=ball, c=P["c"])
    cone = dict(z=P["p"], l=P["l"], q=P["q"])
    # SCS's default data normalisation diverges on this badly scaled problem; normalize=False converges
    out = scs.solve(data, cone, eps_abs=1e-7, eps_rel=1e-7, max_iters=100000, normalize=False, verbose=False)
    print(f"[verify] SCS {scs.__version__} (first-order, normalize=False): status={out['info']['status']} iters={out['info']['iter']}")
    res[f"SCS {scs.__version__}"] = (float(P["c"] @ out["x"]), out["x"])

    ref = res[REF][0]
    worst = 0.0
    for name, (obj, x) in res.items():
        eq, lin, soc = residuals(P, x)
        rel = abs(obj - ref) / max(1.0, abs(ref))
        feas = max(eq, lin, soc) <= 1e-6
        if feas:
            worst = max(worst, rel)
        print(f"[verify] {name:30s} obj={obj:.9f}  rel.diff={rel:.2e}  "
              f"res: eq={eq:.1e} lin={lin:.1e} soc={soc:.1e}" + ("" if feas else "  (not converged to 1e-6 feasibility: ignored)"))
    ok = worst < 1e-5
    print(f"[verify] max relative objective difference of the feasible (res<=1e-6) solutions to the demo's solution: {worst:.2e} -> {'AGREE' if ok else 'DISAGREE'}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1]))
