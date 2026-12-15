//! Grains dropped on flat ground come to rest on it, touching, with no NaN (native build).
use dirt_core::{Params, Slab};

#[test]
fn a_column_of_grains_settles_on_flat_ground() {
    let (t_n, t_v) = (64.0, 65usize);
    let prm = Params {
        r: 0.08, cell_s: 0.19, gy: -9.81, mu_s: 0.85, mu_k: 0.55, mu_g: 0.9, v_max: 6.0, v_fresh: 2.0,
        dv_max: 0.5, damp: 0.998, plate: 0.06, under_floor: 0.7, t_n, t_v, t_cell: 0.25, t_half: 8.0,
    };
    let mut s = Slab::new(prm);
    s.h = vec![1.0; t_v * t_v];
    let n = 400;
    s.ensure(n);
    s.m = n;
    for i in 0..n {
        let (a, b, c) = (i % 5, (i / 5) % 5, i / 25);
        s.x[i * 4] = a as f32 * 0.17;
        s.x[i * 4 + 1] = 1.5 + c as f32 * 0.17;
        s.x[i * 4 + 2] = b as f32 * 0.17;
    }
    let h = 1.0 / 120.0;
    for _ in 0..1200 {
        s.predict(h);
        s.build_hash();
        s.gather_neighbours(0.03);
        for _ in 0..4 {
            s.contacts();
            s.boundary(0);
        }
        s.finish(h);
    }
    let mut lowest = f32::MAX;
    for i in 0..n {
        let (y, vy) = (s.x[i * 4 + 1], s.v[i * 4 + 1]);
        assert!(y.is_finite() && vy.is_finite());
        lowest = lowest.min(y);
        assert!(y > 1.0 + 0.08 - 0.03, "grain {i} sank into the ground: {y}");
        assert!(vy.abs() < 0.5, "grain {i} still moving: {vy}");
    }
    assert!((lowest - 1.08).abs() < 0.03, "the pile's bottom rests on the ground: {lowest}");
}
