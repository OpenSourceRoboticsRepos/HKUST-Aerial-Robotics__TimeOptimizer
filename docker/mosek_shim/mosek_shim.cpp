// Licence-free MOSEK 8.1 C-API subset backed by Clarabel (default) or ECOS (MOSEK_SHIM_SOLVER=ecos),
// both open-source interior-point conic solvers.
//
// The MSK_* calls made by time_optimizer.cpp are recorded verbatim
// (variable bounds, constraint rows + bounds, QUAD / RQUAD cones, linear
// objective) and converted on MSK_optimizetrm() into the standard conic form
//
//     min c'x  s.t.  A x = b,  h - G x in R_+^l x Q^{q1} x ... x Q^{qN}
//
// using only exact reformulations:
//   * FX bounds              -> equality rows
//   * LO / UP / RA bounds     -> one or two rows of the non-negative orthant
//   * QUAD cone  x0 >= ||x1..||                -> second-order cone as is
//   * RQUAD cone 2 x0 x1 >= ||x2..||^2, x0,x1>=0 ->
//         ((x0+x1)/sqrt2, (x0-x1)/sqrt2, x2, ...) in Q   (same set)
//
// After solving, the primal solution is checked against the ORIGINAL
// MOSEK-form problem (bounds, rows, cones) and the residuals are printed.
// Clarabel solves  [A;G] x + s = [b;h], s in {0}^p x R+^l x Q..., i.e. the same set.
// If TIMEOPT_SOCP_DUMP=<file> is set, the standard-form problem and the shim's
// solution are written to <file> so that it can be re-solved by other solvers
// (ECOS, SCS, Clarabel-Python) for cross-checking (see docker/verify_socp.py).
#include "mosek.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

extern "C" {
#include "ecos.h"
}
extern "C" {
#include "clarabel.h"
}

namespace {

struct Bound { MSKboundkeye bk = MSK_BK_FR; double bl = 0, bu = 0; };
struct Cone  { MSKconetypee ct; std::vector<int> mem; };

struct Task {
  int numcon = 0, numvar = 0;
  std::vector<Bound> vb, cb;
  std::vector<std::vector<std::pair<int, double>>> rows;
  std::vector<Cone> cones;
  std::vector<double> c;
  bool maximize = false;
  bool verbose = false;
  // results
  MSKsolstae solsta = MSK_SOL_STA_UNKNOWN;
  std::vector<double> x;
  double pobj = 0;
};

inline bool finite_lo(const Bound &b) { return (b.bk == MSK_BK_LO || b.bk == MSK_BK_RA) && b.bl > -MSK_INFINITY; }
inline bool finite_up(const Bound &b) { return (b.bk == MSK_BK_UP || b.bk == MSK_BK_RA) && b.bu < MSK_INFINITY; }

struct Triplets {
  std::vector<idxint> r, cidx; std::vector<double> v;
  void add(idxint i, idxint j, double val) { if (val != 0.0) { r.push_back(i); cidx.push_back(j); v.push_back(val); } }
  // to CCS
  void ccs(int ncol, std::vector<pfloat> &pr, std::vector<idxint> &jc, std::vector<idxint> &ir) const {
    std::vector<size_t> ord(v.size());
    for (size_t k = 0; k < ord.size(); ++k) ord[k] = k;
    std::stable_sort(ord.begin(), ord.end(), [&](size_t a, size_t b) {
      return cidx[a] != cidx[b] ? cidx[a] < cidx[b] : r[a] < r[b]; });
    pr.clear(); ir.clear(); jc.assign(ncol + 1, 0);
    for (size_t k : ord) { pr.push_back(v[k]); ir.push_back(r[k]); jc[cidx[k] + 1]++; }
    for (int j = 0; j < ncol; ++j) jc[j + 1] += jc[j];
  }
};

}  // namespace

struct mskenv_s  { int dummy; };
struct msktask_s { Task t; };

extern "C" {

MSKrescodee MSK_makeenv(MSKenv_t *env, MSKCONST char *) { *env = new mskenv_s(); return MSK_RES_OK; }
MSKrescodee MSK_deleteenv(MSKenv_t *env) { delete *env; *env = nullptr; return MSK_RES_OK; }
MSKrescodee MSK_maketask(MSKenv_t, MSKint32t, MSKint32t, MSKtask_t *task) {
  *task = new msktask_s();
  const char *v = getenv("MOSEK_SHIM_VERBOSE");
  (*task)->t.verbose = v && *v && *v != '0';
  return MSK_RES_OK;
}
MSKrescodee MSK_deletetask(MSKtask_t *task) { delete *task; *task = nullptr; return MSK_RES_OK; }
MSKrescodee MSK_linkfunctotaskstream(MSKtask_t task, MSKstreamtypee, void *, MSKstreamfunc) { task->t.verbose = true; return MSK_RES_OK; }
MSKrescodee MSK_putintparam(MSKtask_t, MSKiparame, MSKint32t) { return MSK_RES_OK; }

MSKrescodee MSK_appendcons(MSKtask_t task, MSKint32t num) {
  Task &t = task->t; t.numcon += num; t.cb.resize(t.numcon); t.rows.resize(t.numcon); return MSK_RES_OK;
}
MSKrescodee MSK_appendvars(MSKtask_t task, MSKint32t num) {
  Task &t = task->t; t.numvar += num; t.vb.resize(t.numvar); t.c.resize(t.numvar, 0.0); return MSK_RES_OK;
}
MSKrescodee MSK_putvarbound(MSKtask_t task, MSKint32t j, MSKboundkeye bk, MSKrealt bl, MSKrealt bu) {
  Task &t = task->t; if (j < 0 || j >= t.numvar) return MSK_RES_ERR_SHIM;
  t.vb[j].bk = bk; t.vb[j].bl = bl; t.vb[j].bu = bu; return MSK_RES_OK;
}
MSKrescodee MSK_putconbound(MSKtask_t task, MSKint32t i, MSKboundkeye bk, MSKrealt bl, MSKrealt bu) {
  Task &t = task->t; if (i < 0 || i >= t.numcon) return MSK_RES_ERR_SHIM;
  t.cb[i].bk = bk; t.cb[i].bl = bl; t.cb[i].bu = bu; return MSK_RES_OK;
}
MSKrescodee MSK_putarow(MSKtask_t task, MSKint32t i, MSKint32t nzi, MSKCONST MSKint32t *subi, MSKCONST MSKrealt *vali) {
  Task &t = task->t; if (i < 0 || i >= t.numcon) return MSK_RES_ERR_SHIM;
  t.rows[i].clear();
  for (int k = 0; k < nzi; ++k) {
    if (subi[k] < 0 || subi[k] >= t.numvar) return MSK_RES_ERR_SHIM;
    t.rows[i].push_back({subi[k], vali[k]});
  }
  return MSK_RES_OK;
}
MSKrescodee MSK_appendcone(MSKtask_t task, MSKconetypee ct, MSKrealt, MSKint32t nummem, MSKCONST MSKint32t *submem) {
  Task &t = task->t; Cone c; c.ct = ct; c.mem.assign(submem, submem + nummem);
  for (int m : c.mem) if (m < 0 || m >= t.numvar) return MSK_RES_ERR_SHIM;
  t.cones.push_back(c); return MSK_RES_OK;
}
MSKrescodee MSK_putclist(MSKtask_t task, MSKint32t num, MSKCONST MSKint32t *subj, MSKCONST MSKrealt *val) {
  Task &t = task->t;
  for (int k = 0; k < num; ++k) { if (subj[k] < 0 || subj[k] >= t.numvar) return MSK_RES_ERR_SHIM; t.c[subj[k]] = val[k]; }
  return MSK_RES_OK;
}
MSKrescodee MSK_putobjsense(MSKtask_t task, MSKobjsensee s) { task->t.maximize = (s == MSK_OBJECTIVE_SENSE_MAXIMIZE); return MSK_RES_OK; }

MSKrescodee MSK_optimizetrm(MSKtask_t task, MSKrescodee *trmcode) {
  Task &t = task->t;
  const int n = t.numvar;
  Triplets A, G;
  std::vector<double> b, h;
  int p = 0, m = 0;

  auto add_eq = [&](const std::vector<std::pair<int, double>> &row, double rhs) {
    for (auto &e : row) A.add(p, e.first, e.second); b.push_back(rhs); ++p; };
  // a'x <= u  <=>  h - Gx = u - a'x >= 0
  auto add_le = [&](const std::vector<std::pair<int, double>> &row, double u, double sgn) {
    for (auto &e : row) G.add(m, e.first, sgn * e.second); h.push_back(sgn * u); ++m; };

  // ---- linear part: variable bounds then constraint rows
  for (int j = 0; j < n; ++j) {
    std::vector<std::pair<int, double>> row{{j, 1.0}};
    const Bound &bd = t.vb[j];
    if (bd.bk == MSK_BK_FX) add_eq(row, bd.bl);
    else { if (finite_up(bd)) add_le(row, bd.bu, 1.0); if (finite_lo(bd)) add_le(row, bd.bl, -1.0); }
  }
  for (int i = 0; i < t.numcon; ++i) {
    const Bound &bd = t.cb[i];
    if (bd.bk == MSK_BK_FX) add_eq(t.rows[i], bd.bl);
    else { if (finite_up(bd)) add_le(t.rows[i], bd.bu, 1.0); if (finite_lo(bd)) add_le(t.rows[i], bd.bl, -1.0); }
  }
  const int l = m;
  // ---- cones
  std::vector<idxint> q;
  const double is2 = 1.0 / std::sqrt(2.0);
  for (const Cone &c : t.cones) {
    if (c.ct == MSK_CT_QUAD) {
      for (int v : c.mem) { G.add(m, v, -1.0); h.push_back(0.0); ++m; }
      q.push_back(c.mem.size());
    } else {  // RQUAD
      G.add(m, c.mem[0], -is2); G.add(m, c.mem[1], -is2); h.push_back(0.0); ++m;
      G.add(m, c.mem[0], -is2); G.add(m, c.mem[1], +is2); h.push_back(0.0); ++m;
      for (size_t k = 2; k < c.mem.size(); ++k) { G.add(m, c.mem[k], -1.0); h.push_back(0.0); ++m; }
      q.push_back(c.mem.size());
    }
  }
  std::vector<double> cc(t.c);
  if (t.maximize) for (double &v : cc) v = -v;

  std::vector<pfloat> Gpr, Apr; std::vector<idxint> Gjc, Gir, Ajc, Air;
  G.ccs(n, Gpr, Gjc, Gir); A.ccs(n, Apr, Ajc, Air);

  // serialise the problem BEFORE ECOS_setup: ECOS equilibrates G, A, h, b in place
  std::string dumptxt;
  const char *dump = getenv("TIMEOPT_SOCP_DUMP");
  if (dump && *dump) {
    char buf[128];
    auto put = [&](const char *fmt, auto... a) { std::snprintf(buf, sizeof buf, fmt, a...); dumptxt += buf; };
    put("%d %d %d %d %zu\n", n, m, p, l, q.size());
    for (idxint v : q) put("%ld ", (long)v); put("\n");
    for (double v : cc) put("%.17g ", v); put("\n");
    for (double v : h) put("%.17g ", v); put("\n");
    for (double v : b) put("%.17g ", v); put("\n");
    put("%zu\n", G.v.size());
    for (size_t k = 0; k < G.v.size(); ++k) put("%ld %ld %.17g\n", (long)G.r[k], (long)G.cidx[k], G.v[k]);
    put("%zu\n", A.v.size());
    for (size_t k = 0; k < A.v.size(); ++k) put("%ld %ld %.17g\n", (long)A.r[k], (long)A.cidx[k], A.v[k]);
  }

  const char *be = getenv("MOSEK_SHIM_SOLVER");
  const bool use_ecos = be && std::string(be) == "ecos";
  long flag = 0; int iters = 0; double solve_ms = 0, gap = 0, pres = 0, dres = 0;
  std::string solver_name;
  if (use_ecos) {
    pwork *w = ECOS_setup(n, m, p, l, (idxint)q.size(), q.empty() ? nullptr : q.data(), 0,
                          Gpr.data(), Gjc.data(), Gir.data(),
                          p ? Apr.data() : nullptr, p ? Ajc.data() : nullptr, p ? Air.data() : nullptr,
                          cc.data(), h.data(), p ? b.data() : nullptr);
    if (!w) { *trmcode = MSK_RES_ERR_SHIM; return MSK_RES_ERR_SHIM; }
    w->stgs->verbose = t.verbose ? 1 : 0;
    w->stgs->maxit = 200;
    flag = ECOS_solve(w);
    iters = (int)w->info->iter;
    solve_ms = (w->info->tsetup + w->info->tsolve) * 1e3;
    gap = w->info->gap; pres = w->info->pres; dres = w->info->dres;
    solver_name = std::string("ECOS ") + ECOS_VERSION;
    if (flag == ECOS_OPTIMAL) t.solsta = MSK_SOL_STA_OPTIMAL;
    else if (flag == ECOS_OPTIMAL + ECOS_INACC_OFFSET) t.solsta = MSK_SOL_STA_NEAR_OPTIMAL;
    else if (flag == ECOS_PINF) t.solsta = MSK_SOL_STA_PRIM_INFEAS_CER;
    else if (flag == ECOS_DINF) t.solsta = MSK_SOL_STA_DUAL_INFEAS_CER;
    else if (flag == ECOS_PINF + ECOS_INACC_OFFSET) t.solsta = MSK_SOL_STA_NEAR_PRIM_INFEAS_CER;
    else if (flag == ECOS_DINF + ECOS_INACC_OFFSET) t.solsta = MSK_SOL_STA_NEAR_DUAL_INFEAS_CER;
    else t.solsta = MSK_SOL_STA_UNKNOWN;
    t.x.assign(w->x, w->x + n);
    ECOS_cleanup(w, 0);
  } else {
    // Clarabel form: min c'x  s.t.  [A;G] x + s = [b;h],  s in {0}^p x R+^l x SOC...
    Triplets K;
    for (size_t k = 0; k < A.v.size(); ++k) K.add(A.r[k], A.cidx[k], A.v[k]);
    for (size_t k = 0; k < G.v.size(); ++k) K.add(p + G.r[k], G.cidx[k], G.v[k]);
    std::vector<pfloat> Kpr; std::vector<idxint> Kjc, Kir;
    K.ccs(n, Kpr, Kjc, Kir);
    std::vector<uintptr_t> kjc(Kjc.begin(), Kjc.end()), kir(Kir.begin(), Kir.end()), pjc(n + 1, 0);
    std::vector<double> rhs(b); rhs.insert(rhs.end(), h.begin(), h.end());
    ClarabelCscMatrix Pm, Am;
    clarabel_CscMatrix_init(&Pm, n, n, pjc.data(), nullptr, nullptr);
    clarabel_CscMatrix_init(&Am, p + m, n, kjc.data(), kir.data(), Kpr.data());
    std::vector<ClarabelSupportedConeT> cones;
    auto mk = [](ClarabelSupportedConeT_Tag tag, uintptr_t d) {
      ClarabelSupportedConeT c; std::memset(&c, 0, sizeof c); c.tag = tag; c.zero_cone_t = d; return c; };
    if (p) cones.push_back(mk(ClarabelZeroConeT_Tag, p));
    if (l) cones.push_back(mk(ClarabelNonnegativeConeT_Tag, l));
    for (idxint d : q) cones.push_back(mk(ClarabelSecondOrderConeT_Tag, d));
    ClarabelDefaultSettings st = clarabel_DefaultSettings_default();
    st.verbose = t.verbose;
    st.tol_gap_abs = st.tol_gap_rel = st.tol_feas = 1e-9;
    ClarabelDefaultSolver *sv = clarabel_DefaultSolver_new(&Pm, cc.data(), &Am, rhs.data(), cones.size(), cones.data(), &st);
    if (!sv) { *trmcode = MSK_RES_ERR_SHIM; return MSK_RES_ERR_SHIM; }
    clarabel_DefaultSolver_solve(sv);
    ClarabelDefaultSolution so = clarabel_DefaultSolver_solution(sv);
    flag = so.status; iters = so.iterations; solve_ms = so.solve_time * 1e3;
    gap = std::fabs(so.obj_val - so.obj_val_dual); pres = so.r_prim; dres = so.r_dual;
    solver_name = "Clarabel 0.11.1";
    switch (so.status) {
      case ClarabelSolved: t.solsta = MSK_SOL_STA_OPTIMAL; break;
      case ClarabelAlmostSolved: t.solsta = MSK_SOL_STA_NEAR_OPTIMAL; break;
      case ClarabelPrimalInfeasible: t.solsta = MSK_SOL_STA_PRIM_INFEAS_CER; break;
      case ClarabelDualInfeasible: t.solsta = MSK_SOL_STA_DUAL_INFEAS_CER; break;
      case ClarabelAlmostPrimalInfeasible: t.solsta = MSK_SOL_STA_NEAR_PRIM_INFEAS_CER; break;
      case ClarabelAlmostDualInfeasible: t.solsta = MSK_SOL_STA_NEAR_DUAL_INFEAS_CER; break;
      default: t.solsta = MSK_SOL_STA_UNKNOWN;
    }
    t.x.assign(so.x, so.x + n);
    clarabel_DefaultSolver_free(sv);
  }
  t.pobj = 0; for (int j = 0; j < n; ++j) t.pobj += t.c[j] * t.x[j];

  // ---- residuals w.r.t. the ORIGINAL (MOSEK-form) problem
  double vb_viol = 0, cb_viol = 0, cone_viol = 0;
  auto viol = [](const Bound &bd, double v) {
    double e = 0;
    if (bd.bk == MSK_BK_FX) e = std::fabs(v - bd.bl);
    if (finite_lo(bd)) e = std::max(e, bd.bl - v);
    if (finite_up(bd)) e = std::max(e, v - bd.bu);
    return std::max(0.0, e); };
  for (int j = 0; j < n; ++j) vb_viol = std::max(vb_viol, viol(t.vb[j], t.x[j]));
  for (int i = 0; i < t.numcon; ++i) {
    double a = 0; for (auto &e : t.rows[i]) a += e.second * t.x[e.first];
    cb_viol = std::max(cb_viol, viol(t.cb[i], a));
  }
  for (const Cone &c : t.cones) {
    double ss = 0;
    if (c.ct == MSK_CT_QUAD) {
      for (size_t k = 1; k < c.mem.size(); ++k) ss += t.x[c.mem[k]] * t.x[c.mem[k]];
      cone_viol = std::max(cone_viol, std::sqrt(ss) - t.x[c.mem[0]]);
    } else {
      for (size_t k = 2; k < c.mem.size(); ++k) ss += t.x[c.mem[k]] * t.x[c.mem[k]];
      double x0 = t.x[c.mem[0]], x1 = t.x[c.mem[1]];
      // distance-like measure: sqrt(ss) - sqrt(2 x0 x1)
      cone_viol = std::max({cone_viol, -x0, -x1, std::sqrt(ss) - std::sqrt(std::max(0.0, 2 * x0 * x1))});
    }
  }
  static const char *sta[] = {"UNKNOWN", "OPTIMAL", "NEAR_OPTIMAL", "PRIM_INFEAS", "DUAL_INFEAS", "NEAR_PRIM_INFEAS", "NEAR_DUAL_INFEAS"};
  std::printf("[mosek-shim] %s: status=%s (flag %ld) iters=%d time=%.1f ms | MOSEK task: vars=%d rows=%d cones=%zu "
              "-> standard form n=%d eq=%d lin=%d soc=%zu | primal obj=%.9f gap=%.2e pres=%.2e dres=%.2e\n",
              solver_name.c_str(), sta[t.solsta], flag, iters, solve_ms, n, t.numcon, t.cones.size(), n, p, l, q.size(),
              t.pobj, gap, pres, dres);
  std::printf("[mosek-shim] residuals on original MOSEK-form problem: var-bound %.2e, con-bound %.2e, cone %.2e\n",
              vb_viol, cb_viol, cone_viol);

  if (!dumptxt.empty()) {
    FILE *f = std::fopen(dump, "w");
    if (f) {
      std::fputs(dumptxt.c_str(), f);
      for (double v : t.x) std::fprintf(f, "%.17g ", v); std::fprintf(f, "\n");
      std::fprintf(f, "%.17g %ld\n", t.pobj, flag);
      std::fclose(f);
      std::printf("[mosek-shim] standard-form SOCP dumped to %s\n", dump);
    }
  }
  *trmcode = MSK_RES_OK;
  return MSK_RES_OK;
}

MSKrescodee MSK_solutionsummary(MSKtask_t, MSKstreamtypee) { return MSK_RES_OK; }
MSKrescodee MSK_getsolsta(MSKtask_t task, MSKsoltypee, MSKsolstae *solsta) { *solsta = task->t.solsta; return MSK_RES_OK; }
MSKrescodee MSK_getxx(MSKtask_t task, MSKsoltypee, MSKrealt *xx) {
  std::copy(task->t.x.begin(), task->t.x.end(), xx); return task->t.x.empty() ? MSK_RES_ERR_SHIM : MSK_RES_OK;
}
MSKrescodee MSK_getprimalobj(MSKtask_t task, MSKsoltypee, MSKrealt *o) { *o = task->t.pobj; return MSK_RES_OK; }
MSKrescodee MSK_getcodedesc(MSKrescodee code, char *symname, char *str) {
  std::snprintf(symname, MSK_MAX_STR_LEN, code == MSK_RES_OK ? "MSK_RES_OK" : "MSK_RES_ERR_SHIM");
  std::snprintf(str, MSK_MAX_STR_LEN, code == MSK_RES_OK ? "No error" : "mosek-shim/ECOS error (see log)");
  return MSK_RES_OK;
}

}  // extern "C"
