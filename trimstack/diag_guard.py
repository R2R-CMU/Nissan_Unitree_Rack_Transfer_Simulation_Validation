"""Refuse diagnostic-solver runs in any scorer or report.

A run made with TRIM_DIAG_IMPRATIO carries DIAG_REFUSAL in its config (solver_diag), state (solver_label)
and audit (solver_label). Scorers call refuse_if_diagnostic() before reading any pass field.
"""
DIAG_REFUSAL = 'diagnostic solver, not valid for any gate'


class DiagnosticRunRefused(RuntimeError):
    pass


def diagnostic_marks(audit=None, state=None, config=None):
    """Return the diagnostic marks found in the given records (empty list when the run is clean)."""
    marks = []
    for name, rec in (('audit', audit), ('state', state), ('config', config)):
        if not rec:
            continue
        if rec.get('solver_label') or (name == 'config' and rec.get('solver_diag')):
            marks.append(name)
    return marks


def refuse_if_diagnostic(run_name, audit=None, state=None, config=None):
    marks = diagnostic_marks(audit=audit, state=state, config=config)
    if marks:
        raise DiagnosticRunRefused('%s: %s (marked in %s)' % (run_name, DIAG_REFUSAL, ', '.join(marks)))
