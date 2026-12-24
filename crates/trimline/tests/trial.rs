use helicoid::{LieGroup, SO3, SO3Tangent};
use helicoid_linalg::Vector;
use nalgebra::{Matrix3, Vector3};
use skeg::optimize::Slope;
use trimline::Rotation;

fn h64(v: &Vector3<f64>) -> SO3Tangent<f64> { SO3Tangent { phi: Vector([v[0], v[1], v[2]]) } }

fn draws() -> Vec<Vector3<f64>> {
    let mut s = 7_u64;
    let mut u = || { s ^= s << 13; s ^= s >> 7; s ^= s << 17; (s >> 11) as f64 / (1_u64 << 53) as f64 * 2.0 - 1.0 };
    (0..20_000).map(|i| {
        let d = Vector3::new(u(), u(), u()).normalize();
        d * 10_f64.powf(-9.0 + 9.49 * f64::from(i) / 20_000.0)
    }).collect()
}

#[test]
fn compare() {
    let mut worst = [0.0_f64; 8];
    for t in draws() {
        let r = Rotation::<f64>::exp(&t);
        let h = SO3::exp(&h64(&t));
        let q = h.quat();
        let (w, v) = r.quaternion();
        worst[0] = worst[0].max((w - q.w).abs()).max((v[0] - q.x).abs().max((v[1] - q.y).abs()).max((v[2] - q.z).abs()) / t.norm().min(1.0));
        worst[1] = worst[1].max((r.log() - t).norm() / t.norm());
        let hj = SO3::jr(&h64(&t)); let hi = SO3::jr_inv(&h64(&t));
        let j = Rotation::right_jacobian(&t); let ji = Rotation::right_jacobian_inverse(&t);
        for a in 0..3 { for b in 0..3 {
            worst[2] = worst[2].max((j[(a, b)] - hj.get(a, b)).abs());
            worst[3] = worst[3].max((ji[(a, b)] - hi.get(a, b)).abs() / ji.amax());
        }}
        // single precision against double
        let s: Vector3<f32> = t.cast(); let d: Vector3<f64> = s.cast();
        let (rs, rd) = (Rotation::<f32>::exp(&s), Rotation::<f64>::exp(&d));
        worst[4] = worst[4].max((rs.quaternion().1.cast::<f64>() - rd.quaternion().1).norm() / d.norm().min(1.0));
        worst[5] = worst[5].max((rs.log().cast::<f64>() - rs_log(&rs)).norm() / d.norm());
        worst[6] = worst[6].max((Rotation::right_jacobian(&s).cast::<f64>() - Rotation::right_jacobian(&d)).amax());
        let e: Matrix3<f64> = Rotation::right_jacobian_inverse(&s).cast::<f64>() - Rotation::right_jacobian_inverse(&d);
        worst[7] = worst[7].max(e.amax());
    }
    println!("f64 against helicoid: exp {:.1e}, log(exp) {:.1e}, jr {:.1e}, jr_inv {:.1e}", worst[0], worst[1], worst[2], worst[3]);
    println!("f32 against f64: exp {:.1e}, log {:.1e}, jr {:.1e}, jr_inv {:.1e}", worst[4], worst[5], worst[6], worst[7]);
    // derivatives through it: d log(exp(t) exp(e)) / de = jr_inv(log)
    let t = Vector3::new(0.3_f64, -0.8, 1.1);
    let x = Vector3::from_fn(|i, _| { let mut s = [0.0; 3]; s[i] = 1.0; Slope::<f64, 3> { value: t[i], slopes: s } });
    let y = Rotation::exp(&x).act(&Vector3::new(Slope::from(1.0), Slope::from(2.0), Slope::from(3.0)));
    println!("{:?}", y[0]);
}

fn rs_log(r: &Rotation<f32>) -> Vector3<f64> {
    let (w, v) = r.quaternion();
    let v: Vector3<f64> = v.cast();
    let n = v.norm();
    if n == 0.0 { return v; }
    v * (2.0 * n.atan2(f64::from(*w)) / n)
}
