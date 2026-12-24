//! Bracketed root finding for the boundary solvers.

/// Root of `f` in `[a, b]` by the Illinois variant of regula falsi (superlinear, always bracketed).
///
/// `fa` and `fb` are the values at the ends and should have opposite signs; if they do not, the end
/// with the smaller `|f|` is returned. Stops when the bracket, or the change between successive
/// iterates, is below `rel_tol·|c|`.
pub(crate) fn illinois(
    mut f: impl FnMut(f64) -> f64,
    mut a: f64,
    mut b: f64,
    mut fa: f64,
    mut fb: f64,
    rel_tol: f64,
) -> f64 {
    if fa == 0.0 {
        return a;
    }
    if fb == 0.0 {
        return b;
    }
    if fa.signum() == fb.signum() {
        return if fa.abs() < fb.abs() { a } else { b };
    }
    let mut last_replaced_b = false;
    let mut c = 0.5 * (a + b);
    let mut c_prev = f64::NAN;
    for _ in 0..200 {
        c = (a * fb - b * fa) / (fb - fa);
        if !(c > a.min(b) && c < a.max(b)) {
            c = 0.5 * (a + b);
        }
        let fc = f(c);
        // Converged when the bracket is small, or when successive iterates agree to the tolerance (the
        // Illinois iteration is superlinear, so the error is then far below the change).
        if fc == 0.0 || (b - a).abs() <= rel_tol * c.abs() || (c - c_prev).abs() <= rel_tol * c.abs() {
            return c;
        }
        c_prev = c;
        // Anderson-Björck: when the same end is replaced twice in a row, the retained end's value is
        // scaled by m = 1 − f_c/f_old (0.5 if that is not positive).
        if fc.signum() == fb.signum() {
            if last_replaced_b {
                let m = 1.0 - fc / fb;
                fa *= if m > 0.0 { m } else { 0.5 };
            }
            b = c;
            fb = fc;
            last_replaced_b = true;
        } else {
            if !last_replaced_b {
                let m = 1.0 - fc / fa;
                fb *= if m > 0.0 { m } else { 0.5 };
            }
            a = c;
            fa = fc;
            last_replaced_b = false;
        }
    }
    c
}

#[cfg(test)]
mod tests {
    use super::illinois;

    #[test]
    fn finds_root_of_monotone_function() {
        let f = |x: f64| x * x * x - 2.0;
        let r = illinois(f, 0.0, 4.0, -2.0, 62.0, 1e-12);
        assert!((r - 2f64.cbrt()).abs() < 1e-10);
    }
}
