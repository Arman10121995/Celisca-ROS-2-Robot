// Robot Lab extension to MuJoCo 3.12.0. Only the requesting thread's
// next matching mj_flex call may reuse a completed forward pass.
static mjTHREADLOCAL const mjModel* lab_model;
static mjTHREADLOCAL mjData* lab_data;
static mjTHREADLOCAL int lab_hit;

MJAPI int mj_robotLabStaticFlexOnce(const mjModel* m, mjData* d) {
  int previous = lab_hit;
  lab_hit = 0;
  lab_model = m;
  lab_data = d;
  return previous;
}

static int lab_reuse(const mjModel* m, mjData* d) {
  if (lab_model != m || lab_data != d) {
    return 0;
  }
  lab_model = NULL;
  lab_data = NULL;
  // A reset (including MuJoCo's automatic reset) invalidates all bounds.
  // Never reuse per-vertex Jacobians, moving bodies or an interpolated mesh.
  if (!(d->time > 0) || !mjDISABLED(mjDSBL_MIDPHASE) || !m->nflex ||
      m->nJfv || m->nJfe) {
    return 0;
  }
  for (int i=0; i < m->nflex; ++i) {
    if (!m->flex_rigid[i] || m->flex_interp[i]) {
      return 0;
    }
  }
  for (int i=0; i < m->nflexvert; ++i) {
    if (m->flex_vertbodyid[i] != 0) {
      return 0;
    }
  }
  lab_hit = 1;
  return 1;
}
