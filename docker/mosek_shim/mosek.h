/*
 * Minimal, licence-free stand-in for the MOSEK 8.1 C API ("mosek.h").
 *
 * Only the subset used by time_optimizer/src/time_optimizer.cpp is provided.
 * The calls build the same conic problem MOSEK would receive (variable
 * bounds, linear constraints with bounds, quadratic and rotated quadratic
 * cones, linear objective) and solve it with the open-source interior-point
 * SOCP solver ECOS (https://github.com/embotech/ecos, GPLv3).
 *
 * This file replaces third_party/include/mosek.h inside the Docker image only;
 * the upstream repository is not modified.
 */
#ifndef MOSEK_SHIM_H
#define MOSEK_SHIM_H

#ifdef __cplusplus
extern "C" {
#endif

#define MSKCONST const
#define MSKAPI
#define MSK_INFINITY 1.0e30
#define MSK_MAX_STR_LEN 1024

typedef int    MSKint32t;
typedef double MSKrealt;
typedef struct mskenv_s  *MSKenv_t;
typedef struct msktask_s *MSKtask_t;

typedef enum { MSK_RES_OK = 0, MSK_RES_ERR_SHIM = 1 } MSKrescodee;
typedef enum { MSK_BK_LO = 0, MSK_BK_UP = 1, MSK_BK_FX = 2, MSK_BK_FR = 3, MSK_BK_RA = 4 } MSKboundkeye;
typedef enum { MSK_CT_QUAD = 0, MSK_CT_RQUAD = 1 } MSKconetypee;
typedef enum { MSK_IPAR_OPTIMIZER = 0, MSK_IPAR_NUM_THREADS = 1 } MSKiparame;
typedef enum { MSK_OPTIMIZER_CONIC = 0 } MSKoptimizertypee;
typedef enum { MSK_STREAM_LOG = 0 } MSKstreamtypee;
typedef enum { MSK_OBJECTIVE_SENSE_MINIMIZE = 0, MSK_OBJECTIVE_SENSE_MAXIMIZE = 1 } MSKobjsensee;
typedef enum { MSK_SOL_ITR = 0 } MSKsoltypee;
typedef enum {
  MSK_SOL_STA_UNKNOWN = 0,
  MSK_SOL_STA_OPTIMAL,
  MSK_SOL_STA_NEAR_OPTIMAL,
  MSK_SOL_STA_PRIM_INFEAS_CER,
  MSK_SOL_STA_DUAL_INFEAS_CER,
  MSK_SOL_STA_NEAR_PRIM_INFEAS_CER,
  MSK_SOL_STA_NEAR_DUAL_INFEAS_CER
} MSKsolstae;

typedef void (MSKAPI *MSKstreamfunc)(void *handle, MSKCONST char *str);

MSKrescodee MSK_makeenv(MSKenv_t *env, MSKCONST char *dbgfile);
MSKrescodee MSK_deleteenv(MSKenv_t *env);
MSKrescodee MSK_maketask(MSKenv_t env, MSKint32t maxnumcon, MSKint32t maxnumvar, MSKtask_t *task);
MSKrescodee MSK_deletetask(MSKtask_t *task);
MSKrescodee MSK_linkfunctotaskstream(MSKtask_t task, MSKstreamtypee whichstream, void *handle, MSKstreamfunc func);
MSKrescodee MSK_putintparam(MSKtask_t task, MSKiparame param, MSKint32t value);
MSKrescodee MSK_appendcons(MSKtask_t task, MSKint32t num);
MSKrescodee MSK_appendvars(MSKtask_t task, MSKint32t num);
MSKrescodee MSK_putvarbound(MSKtask_t task, MSKint32t j, MSKboundkeye bk, MSKrealt bl, MSKrealt bu);
MSKrescodee MSK_putconbound(MSKtask_t task, MSKint32t i, MSKboundkeye bk, MSKrealt bl, MSKrealt bu);
MSKrescodee MSK_putarow(MSKtask_t task, MSKint32t i, MSKint32t nzi, MSKCONST MSKint32t *subi, MSKCONST MSKrealt *vali);
MSKrescodee MSK_appendcone(MSKtask_t task, MSKconetypee ct, MSKrealt conepar, MSKint32t nummem, MSKCONST MSKint32t *submem);
MSKrescodee MSK_putclist(MSKtask_t task, MSKint32t num, MSKCONST MSKint32t *subj, MSKCONST MSKrealt *val);
MSKrescodee MSK_putobjsense(MSKtask_t task, MSKobjsensee sense);
MSKrescodee MSK_optimizetrm(MSKtask_t task, MSKrescodee *trmcode);
MSKrescodee MSK_solutionsummary(MSKtask_t task, MSKstreamtypee whichstream);
MSKrescodee MSK_getsolsta(MSKtask_t task, MSKsoltypee whichsol, MSKsolstae *solsta);
MSKrescodee MSK_getxx(MSKtask_t task, MSKsoltypee whichsol, MSKrealt *xx);
MSKrescodee MSK_getprimalobj(MSKtask_t task, MSKsoltypee whichsol, MSKrealt *primalobj);
MSKrescodee MSK_getcodedesc(MSKrescodee code, char *symname, char *str);

#ifdef __cplusplus
}
#endif
#endif
