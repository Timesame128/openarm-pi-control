"""Full static-load feasibility, distinct from the feedforward fraction."""
import numpy as np

ARM_BUDGET_NM=np.array([3.,3.,3.,2.,.6,.6,.6])
STATIC_RESERVE_FRACTION=.15


def static_load_report(gravity,budget=None):
    required=np.asarray(gravity,float)
    if required.shape!=(7,) or not np.isfinite(required).all():raise ValueError('Invalid static load')
    budget=ARM_BUDGET_NM if budget is None else np.asarray(budget,float)
    if budget.shape!=(7,) or not np.isfinite(budget).all() or np.any(budget<=0):raise ValueError('Invalid explicit load budget')
    ceiling=budget*(1-STATIC_RESERVE_FRACTION)
    return dict(passed=bool(np.all(np.abs(required)<=ceiling)),required_static_nm=required.tolist(),
                feedforward_65pct_nm=(.65*required).tolist(),static_ceiling_nm=ceiling.tolist(),
                nominal_budget_nm=budget.tolist(),reserve_fraction=STATIC_RESERVE_FRACTION,
                physical_model_accuracy_validated=False)
