// WebNG.drive soft-body solver in Rust -> WebAssembly. A line-for-line port of the hot path of assets/jbeam.js (Soft.step, contacts, triangle-vs-box/capsule)
// plus node-vs-triangle self collision (same algorithm as assets/jbeam-ext.js). The vehicle layer (tyres, engine) stays in JS and is called back
// once per step through the imported function env.forces(dt), exactly where Soft.extra ran in the JS solver.
// All arrays live in wasm memory; JS fills them through wb_ptr(id) and reads x/v/f directly (Float64Array views).

#[link(wasm_import_module = "env")]
extern "C" {
    fn forces(dt: f64);
}

const HS: usize = 4096;

#[derive(Clone, Copy)]
struct Stat { t: u8, c: [f64; 3], m: [f64; 9], h: [f64; 3], r: f64, hs: f64, ax: [f64; 3], fr: f64, mn: [f64; 3], mx: [f64; 3] }

struct State {
    nn: usize, nb: usize, nt: usize, ns: usize, vv: usize, ncore: usize,
    x: Vec<f64>, v: Vec<f64>, f: Vec<f64>, rx: Vec<f64>, mass: Vec<f64>, invm: Vec<f64>, col: Vec<u8>, rad: Vec<f64>,
    ba: Vec<i32>, bb: Vec<i32>, bt: Vec<u8>, bk: Vec<f64>, bc: Vec<f64>, bdef: Vec<f64>, bstr: Vec<f64>, blb: Vec<f64>, bsb: Vec<f64>, blk: Vec<f64>,
    bhia: Vec<f64>, bloa: Vec<f64>, bl0: Vec<f64>, l0: Vec<f64>, alive: Vec<u8>, bhyd: Vec<i32>, bhr: Vec<f64>, hyd: Vec<f64>,
    ta: Vec<i32>, tb: Vec<i32>, tc: Vec<i32>, core: Vec<i32>, gmask: Vec<u8>, sex: Vec<u8>, scol: Vec<i32>,
    h: Vec<f32>, stat_raw: Vec<f64>, stats: Vec<Stat>, hits: Vec<f64>, broken: Vec<i32>, cnt: Vec<i32>,
    gdamp: f64, ground_mu: f64, cdn: f64, self_on: bool, self_th: f64, ncol: usize, wn: usize, wcs: f64, whalf: f64, cell_self: f64,
    gcell: f64, gg: usize, grid: Vec<Vec<u32>>, wstamp: Vec<i32>, wsc: i32,
    drag_on: bool, drag_i: usize, drag_x: f64, drag_y: f64, drag_z: f64, drag_k: f64, drag_max: f64,
    s_head: Vec<i32>, s_et: Vec<i32>, s_en: Vec<i32>, s_cap: usize, s_bb: Vec<f64>, s_stamp: Vec<i32>, s_mark: i32,
}

static mut ST: *mut State = std::ptr::null_mut();
#[inline(always)]
fn st() -> &'static mut State { unsafe { &mut *ST } }

fn z(n: usize) -> Vec<f64> { vec![0.0; n.max(1)] }
fn zi(n: usize) -> Vec<i32> { vec![0; n.max(1)] }
fn zb(n: usize) -> Vec<u8> { vec![0; n.max(1)] }

#[no_mangle]
pub extern "C" fn wb_init(nn: u32, nb: u32, nt: u32, ns: u32, vv: u32, ncore: u32, nhyd: u32) {
    let (nn, nb, nt, ns, vv, ncore, nhyd) = (nn as usize, nb as usize, nt as usize, ns as usize, vv as usize, ncore as usize, nhyd as usize);
    let s = State {
        nn, nb, nt, ns, vv, ncore,
        x: z(nn * 3), v: z(nn * 3), f: z(nn * 3), rx: z(nn * 3), mass: z(nn), invm: z(nn), col: zb(nn), rad: z(nn),
        ba: zi(nb), bb: zi(nb), bt: zb(nb), bk: z(nb), bc: z(nb), bdef: z(nb), bstr: z(nb), blb: z(nb), bsb: z(nb), blk: z(nb),
        bhia: z(nb), bloa: z(nb), bl0: z(nb), l0: z(nb), alive: zb(nb), bhyd: zi(nb), bhr: z(nb), hyd: z(nhyd),
        ta: zi(nt), tb: zi(nt), tc: zi(nt), core: zi(ncore), gmask: zb(nn), sex: zb(nn * nt), scol: zi(nn),
        h: vec![0.0f32; (vv * vv).max(1)], stat_raw: z(ns * 28), stats: Vec::new(), hits: z(60 * 12), broken: zi(nb), cnt: zi(8),
        gdamp: 16.0, ground_mu: 0.55, cdn: 0.0, self_on: true, self_th: 0.04, ncol: 0, wn: 0, wcs: 6.0, whalf: 600.0, cell_self: 0.4,
        gcell: 8.0, gg: 1, grid: Vec::new(), wstamp: Vec::new(), wsc: 0,
        drag_on: false, drag_i: 0, drag_x: 0.0, drag_y: 0.0, drag_z: 0.0, drag_k: 0.0, drag_max: 0.0,
        s_head: vec![-1; HS], s_et: Vec::new(), s_en: Vec::new(), s_cap: 0, s_bb: z(nt * 6), s_stamp: zi(nt), s_mark: 0,
    };
    unsafe {
        if !ST.is_null() { drop(Box::from_raw(ST)); }
        ST = Box::into_raw(Box::new(s));
    }
}

#[no_mangle]
pub extern "C" fn wb_ptr(id: u32) -> u32 {
    let s = st();
    (match id {
        0 => s.x.as_mut_ptr() as usize, 1 => s.v.as_mut_ptr() as usize, 2 => s.f.as_mut_ptr() as usize, 3 => s.rx.as_mut_ptr() as usize,
        4 => s.mass.as_mut_ptr() as usize, 5 => s.invm.as_mut_ptr() as usize, 6 => s.col.as_mut_ptr() as usize, 7 => s.rad.as_mut_ptr() as usize,
        8 => s.ba.as_mut_ptr() as usize, 9 => s.bb.as_mut_ptr() as usize, 10 => s.bt.as_mut_ptr() as usize, 11 => s.bk.as_mut_ptr() as usize,
        12 => s.bc.as_mut_ptr() as usize, 13 => s.bdef.as_mut_ptr() as usize, 14 => s.bstr.as_mut_ptr() as usize, 15 => s.blb.as_mut_ptr() as usize,
        16 => s.bsb.as_mut_ptr() as usize, 17 => s.blk.as_mut_ptr() as usize, 18 => s.bhia.as_mut_ptr() as usize, 19 => s.bloa.as_mut_ptr() as usize,
        20 => s.bl0.as_mut_ptr() as usize, 21 => s.l0.as_mut_ptr() as usize, 22 => s.alive.as_mut_ptr() as usize, 23 => s.bhyd.as_mut_ptr() as usize,
        24 => s.bhr.as_mut_ptr() as usize, 25 => s.hyd.as_mut_ptr() as usize, 26 => s.ta.as_mut_ptr() as usize, 27 => s.tb.as_mut_ptr() as usize,
        28 => s.tc.as_mut_ptr() as usize, 29 => s.core.as_mut_ptr() as usize, 30 => s.gmask.as_mut_ptr() as usize, 31 => s.sex.as_mut_ptr() as usize,
        32 => s.scol.as_mut_ptr() as usize, 33 => s.h.as_mut_ptr() as usize, 34 => s.stat_raw.as_mut_ptr() as usize, 35 => s.hits.as_mut_ptr() as usize,
        36 => s.broken.as_mut_ptr() as usize, 37 => s.cnt.as_mut_ptr() as usize,
        _ => 0,
    }) as u32
}

#[no_mangle]
pub extern "C" fn wb_param(id: u32, val: f64) {
    let s = st();
    match id {
        0 => s.gdamp = val, 1 => s.ground_mu = val, 2 => s.cdn = val, 3 => s.self_on = val > 0.5, 4 => s.self_th = val,
        5 => s.ncol = val as usize, 6 => s.wn = val as usize, 7 => s.wcs = val, 8 => s.whalf = val, 9 => s.cell_self = val,
        _ => {}
    }
}

#[no_mangle]
pub extern "C" fn wb_drag(on: i32, i: i32, x: f64, y: f64, z_: f64, k: f64, max: f64) {
    let s = st();
    s.drag_on = on != 0; s.drag_i = i.max(0) as usize; s.drag_x = x; s.drag_y = y; s.drag_z = z_; s.drag_k = k; s.drag_max = max;
}

/// Called once after JS has filled every array: builds the static-object grid and the self-collision buffers.
#[no_mangle]
pub extern "C" fn wb_finish() {
    let s = st();
    s.stats.clear();
    for k in 0..s.ns {
        let r = &s.stat_raw[k * 28..k * 28 + 28];
        let mut a = Stat { t: r[0] as u8, c: [r[1], r[2], r[3]], m: [0.0; 9], h: [r[13], r[14], r[15]], r: r[16], hs: r[17], ax: [r[18], r[19], r[20]], fr: r[21], mn: [r[22], r[23], r[24]], mx: [r[25], r[26], r[27]] };
        for q in 0..9 { a.m[q] = r[4 + q]; }
        s.stats.push(a);
    }
    s.gg = ((2.0 * s.whalf / s.gcell).ceil() as usize) + 1;
    s.grid = vec![Vec::new(); s.gg * s.gg];
    let g = s.gg as f64;
    for k in 0..s.ns {
        let a = s.stats[k];
        let cl = |v: f64| -> usize { (((v + s.whalf) / s.gcell).floor()).max(0.0).min(g - 1.0) as usize };
        let (x0, x1, z0, z1) = (cl(a.mn[0]), cl(a.mx[0]), cl(a.mn[2]), cl(a.mx[2]));
        for i in x0..=x1 { for j in z0..=z1 { s.grid[i * s.gg + j].push(k as u32); } }
    }
    s.wstamp = vec![0; s.ns + 1]; s.wsc = 0;
    s.s_cap = (s.nt * 48).max(1024);
    s.s_et = vec![0; s.s_cap]; s.s_en = vec![0; s.s_cap];
}

// ------------------------------------------------------------------------------------------------ geometry helpers
fn closest_tri(px: f64, py: f64, pz: f64, v: &[f64; 9], q: &mut [f64; 3], w: &mut [f64; 3]) -> f64 {
    let (ax, ay, az, bx, by, bz, cx, cy, cz) = (v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8]);
    let (abx, aby, abz, acx, acy, acz, apx, apy, apz) = (bx - ax, by - ay, bz - az, cx - ax, cy - ay, cz - az, px - ax, py - ay, pz - az);
    let d1 = abx * apx + aby * apy + abz * apz;
    let d2 = acx * apx + acy * apy + acz * apz;
    let (u, vv, ww);
    if d1 <= 0.0 && d2 <= 0.0 { u = 1.0; vv = 0.0; ww = 0.0; }
    else {
        let (bpx, bpy, bpz) = (px - bx, py - by, pz - bz);
        let d3 = abx * bpx + aby * bpy + abz * bpz;
        let d4 = acx * bpx + acy * bpy + acz * bpz;
        if d3 >= 0.0 && d4 <= d3 { u = 0.0; vv = 1.0; ww = 0.0; }
        else {
            let vc = d1 * d4 - d3 * d2;
            if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 { let t = d1 / (d1 - d3); u = 1.0 - t; vv = t; ww = 0.0; }
            else {
                let (cpx, cpy, cpz) = (px - cx, py - cy, pz - cz);
                let d5 = abx * cpx + aby * cpy + abz * cpz;
                let d6 = acx * cpx + acy * cpy + acz * cpz;
                if d6 >= 0.0 && d5 <= d6 { u = 0.0; vv = 0.0; ww = 1.0; }
                else {
                    let vb = d5 * d2 - d1 * d6;
                    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 { let t = d2 / (d2 - d6); u = 1.0 - t; vv = 0.0; ww = t; }
                    else {
                        let va = d3 * d6 - d5 * d4;
                        if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 { let t = (d4 - d3) / ((d4 - d3) + (d5 - d6)); u = 0.0; vv = 1.0 - t; ww = t; }
                        else { let den = 1.0 / (va + vb + vc); vv = vb * den; ww = vc * den; u = 1.0 - vv - ww; }
                    }
                }
            }
        }
    }
    w[0] = u; w[1] = vv; w[2] = ww;
    q[0] = u * ax + vv * bx + ww * cx; q[1] = u * ay + vv * by + ww * cy; q[2] = u * az + vv * bz + ww * cz;
    let (dx, dy, dz) = (px - q[0], py - q[1], pz - q[2]);
    dx * dx + dy * dy + dz * dz
}

fn tb_test(v: &[f64; 9], h: &[f64; 3], ax: f64, ay: f64, az: f64, bias: f64, best: &mut f64, bn: &mut [f64; 3]) -> bool {
    let l2 = ax * ax + ay * ay + az * az;
    if l2 < 1e-12 { return true; }
    let il = 1.0 / l2.sqrt();
    let (ax, ay, az) = (ax * il, ay * il, az * il);
    let p0 = v[0] * ax + v[1] * ay + v[2] * az;
    let p1 = v[3] * ax + v[4] * ay + v[5] * az;
    let p2 = v[6] * ax + v[7] * ay + v[8] * az;
    let tmin = p0.min(p1).min(p2);
    let tmax = p0.max(p1).max(p2);
    let r = h[0] * ax.abs() + h[1] * ay.abs() + h[2] * az.abs();
    if tmin >= r || tmax <= -r { return false; }
    let d1 = r - tmin;
    let d2 = tmax + r;
    if d1 < d2 { if d1 * bias < *best { *best = d1 * bias; bn[0] = ax; bn[1] = ay; bn[2] = az; } }
    else if d2 * bias < *best { *best = d2 * bias; bn[0] = -ax; bn[1] = -ay; bn[2] = -az; }
    true
}

/// triangle vs oriented box (SAT in box space); returns depth, normal (box -> triangle) in out
fn tri_box(v: &[f64; 9], h: &[f64; 3], out: &mut [f64; 3]) -> f64 {
    let mut best = 1e30;
    let mut bn = [0.0f64; 3];
    let (e0x, e0y, e0z) = (v[3] - v[0], v[4] - v[1], v[5] - v[2]);
    let (e1x, e1y, e1z) = (v[6] - v[3], v[7] - v[4], v[8] - v[5]);
    let (e2x, e2y, e2z) = (v[0] - v[6], v[1] - v[7], v[2] - v[8]);
    if !tb_test(v, h, 1.0, 0.0, 0.0, 1.0, &mut best, &mut bn) || !tb_test(v, h, 0.0, 1.0, 0.0, 1.0, &mut best, &mut bn) || !tb_test(v, h, 0.0, 0.0, 1.0, 1.0, &mut best, &mut bn) { return 0.0; }
    if !tb_test(v, h, e0y * e1z - e0z * e1y, e0z * e1x - e0x * e1z, e0x * e1y - e0y * e1x, 1.0, &mut best, &mut bn) { return 0.0; }
    let e = [e0x, e0y, e0z, e1x, e1y, e1z, e2x, e2y, e2z];
    for k in 0..3 {
        let (ex, ey, ez) = (e[k * 3], e[k * 3 + 1], e[k * 3 + 2]);
        if !tb_test(v, h, 0.0, -ez, ey, 1.08, &mut best, &mut bn) || !tb_test(v, h, ez, 0.0, -ex, 1.08, &mut best, &mut bn) || !tb_test(v, h, -ey, ex, 0.0, 1.08, &mut best, &mut bn) { return 0.0; }
    }
    out[0] = bn[0]; out[1] = bn[1]; out[2] = bn[2];
    if best >= 1e29 { 0.0 } else { best }
}

/// terrain height and normal at (x,z)
fn hn(s: &State, x: f64, zz: f64, n: &mut [f64; 3]) -> f64 {
    let cs = s.wcs; let vv = s.vv;
    let lim = s.wn as f64 - 1e-6;
    let u = ((x + s.whalf) / cs).max(0.0).min(lim);
    let v = ((zz + s.whalf) / cs).max(0.0).min(lim);
    let i = u as usize; let j = v as usize;
    let fu = u - i as f64; let fv = v - j as f64;
    let a = i * vv + j;
    let ha = s.h[a] as f64; let hb = s.h[a + 1] as f64; let hc = s.h[a + vv] as f64; let hd = s.h[a + vv + 1] as f64;
    let (h, gx, gz);
    if fu + fv <= 1.0 { h = ha + fu * (hc - ha) + fv * (hb - ha); gx = (hc - ha) / cs; gz = (hb - ha) / cs; }
    else { h = hd + (1.0 - fu) * (hb - hd) + (1.0 - fv) * (hc - hd); gx = (hd - hb) / cs; gz = (hd - hc) / cs; }
    let il = 1.0 / (gx * gx + 1.0 + gz * gz).sqrt();
    n[0] = -gx * il; n[1] = il; n[2] = -gz * il;
    h
}

// ------------------------------------------------------------------------------------------------ contacts
/// up to three nodes (weights w) against a fixed obstacle; n points from the obstacle outward, d = penetration
fn contact(s: &mut State, i0: usize, i1: i32, i2: i32, w0: f64, w1: f64, w2: f64, nx: f64, ny: f64, nz: f64, d: f64, mu: f64, px: f64, py: f64, pz: f64) {
    let a = i0 * 3;
    let h1 = i1 >= 0; let h2 = i2 >= 0;
    let b = if h1 { i1 as usize * 3 } else { 0 };
    let c = if h2 { i2 as usize * 3 } else { 0 };
    let ww1 = if h1 { w1 } else { 0.0 }; let ww2 = if h2 { w2 } else { 0.0 };
    let im0 = s.invm[i0];
    let im1 = if h1 { s.invm[i1 as usize] } else { 0.0 };
    let im2 = if h2 { s.invm[i2 as usize] } else { 0.0 };
    let inv = w0 * w0 * im0 + ww1 * ww1 * im1 + ww2 * ww2 * im2;
    if inv <= 0.0 { return; }
    let cvx = w0 * s.v[a] + ww1 * s.v[b] + ww2 * s.v[c];
    let cvy = w0 * s.v[a + 1] + ww1 * s.v[b + 1] + ww2 * s.v[c + 1];
    let cvz = w0 * s.v[a + 2] + ww1 * s.v[b + 2] + ww2 * s.v[c + 2];
    let vn = cvx * nx + cvy * ny + cvz * nz;
    let corr = d.min(0.2) * 0.8 / inv;
    s.x[a] += nx * corr * w0 * im0; s.x[a + 1] += ny * corr * w0 * im0; s.x[a + 2] += nz * corr * w0 * im0;
    if h1 { s.x[b] += nx * corr * ww1 * im1; s.x[b + 1] += ny * corr * ww1 * im1; s.x[b + 2] += nz * corr * ww1 * im1; }
    if h2 { s.x[c] += nx * corr * ww2 * im2; s.x[c + 1] += ny * corr * ww2 * im2; s.x[c + 2] += nz * corr * ww2 * im2; }
    if vn >= 0.0 { return; }
    let jn = -vn / inv;
    let mut tx = cvx - vn * nx; let mut ty = cvy - vn * ny; let mut tz = cvz - vn * nz;
    let vt = (tx * tx + ty * ty + tz * tz).sqrt();
    let mut jt = 0.0;
    if vt > 1e-6 { jt = (mu * jn).min(vt / inv); tx /= vt; ty /= vt; tz /= vt; }
    let k0 = jn * w0 * im0; let t0 = jt * w0 * im0;
    s.v[a] += nx * k0 - tx * t0; s.v[a + 1] += ny * k0 - ty * t0; s.v[a + 2] += nz * k0 - tz * t0;
    if h1 { let k1 = jn * ww1 * im1; let t1 = jt * ww1 * im1; s.v[b] += nx * k1 - tx * t1; s.v[b + 1] += ny * k1 - ty * t1; s.v[b + 2] += nz * k1 - tz * t1; }
    if h2 { let k2 = jn * ww2 * im2; let t2 = jt * ww2 * im2; s.v[c] += nx * k2 - tx * t2; s.v[c + 1] += ny * k2 - ty * t2; s.v[c + 2] += nz * k2 - tz * t2; }
    if (-vn > 1.1 || (vt > 1.5 && d > 0.004)) && s.cnt[0] < 60 {
        let o = s.cnt[0] as usize * 12;
        s.hits[o] = px; s.hits[o + 1] = py; s.hits[o + 2] = pz; s.hits[o + 3] = nx; s.hits[o + 4] = ny; s.hits[o + 5] = nz;
        s.hits[o + 6] = -vn; s.hits[o + 7] = vt; s.hits[o + 8] = d; s.hits[o + 9] = jn; s.hits[o + 10] = 1.0 / inv; s.hits[o + 11] = if -vn > 1.1 { 1.0 } else { 0.0 };
        s.cnt[0] += 1;
    }
}

/// node i against triangle (a,b,c) at barycentric weights w; n points from the triangle to the node
fn contact2(s: &mut State, i: usize, a: usize, b: usize, c: usize, w0: f64, w1: f64, w2: f64, nx: f64, ny: f64, nz: f64, d: f64) {
    let (ia, i0, i1, i2) = (s.invm[i], s.invm[a], s.invm[b], s.invm[c]);
    let inv = ia + w0 * w0 * i0 + w1 * w1 * i1 + w2 * w2 * i2;
    if inv <= 0.0 { return; }
    let (n3, a3, b3, c3) = (i * 3, a * 3, b * 3, c * 3);
    let corr = d.min(0.1) * 0.5 / inv;
    s.x[n3] += nx * corr * ia; s.x[n3 + 1] += ny * corr * ia; s.x[n3 + 2] += nz * corr * ia;
    let mut k = corr * w0 * i0; s.x[a3] -= nx * k; s.x[a3 + 1] -= ny * k; s.x[a3 + 2] -= nz * k;
    k = corr * w1 * i1; s.x[b3] -= nx * k; s.x[b3 + 1] -= ny * k; s.x[b3 + 2] -= nz * k;
    k = corr * w2 * i2; s.x[c3] -= nx * k; s.x[c3 + 1] -= ny * k; s.x[c3 + 2] -= nz * k;
    let rx = s.v[n3] - (w0 * s.v[a3] + w1 * s.v[b3] + w2 * s.v[c3]);
    let ry = s.v[n3 + 1] - (w0 * s.v[a3 + 1] + w1 * s.v[b3 + 1] + w2 * s.v[c3 + 1]);
    let rz = s.v[n3 + 2] - (w0 * s.v[a3 + 2] + w1 * s.v[b3 + 2] + w2 * s.v[c3 + 2]);
    let vn = rx * nx + ry * ny + rz * nz;
    if vn >= 0.0 { return; }
    let jn = -vn / inv;
    let mut tx = rx - vn * nx; let mut ty = ry - vn * ny; let mut tz = rz - vn * nz;
    let vt = (tx * tx + ty * ty + tz * tz).sqrt();
    let mut jt = 0.0;
    if vt > 1e-6 { jt = (0.25 * jn).min(vt / inv); tx /= vt; ty /= vt; tz /= vt; }
    let (px, py, pz) = (nx * jn - tx * jt, ny * jn - ty * jt, nz * jn - tz * jt);
    s.v[n3] += px * ia; s.v[n3 + 1] += py * ia; s.v[n3 + 2] += pz * ia;
    k = w0 * i0; s.v[a3] -= px * k; s.v[a3 + 1] -= py * k; s.v[a3 + 2] -= pz * k;
    k = w1 * i1; s.v[b3] -= px * k; s.v[b3 + 1] -= py * k; s.v[b3 + 2] -= pz * k;
    k = w2 * i2; s.v[c3] -= px * k; s.v[c3 + 1] -= py * k; s.v[c3 + 2] -= pz * k;
}

fn collide(s: &mut State) {
    let mut n = [0.0f64; 3];
    for i in 0..s.nn {
        if s.col[i] == 0 { continue; }
        let k = i * 3;
        let (px, py, pz) = (s.x[k], s.x[k + 1], s.x[k + 2]);
        let h = hn(s, px, pz, &mut n);
        let d = (h + s.rad[i] - py) * n[1];
        if d > 0.0 { let mu = s.ground_mu; contact(s, i, -1, -1, 1.0, 0.0, 0.0, n[0], n[1], n[2], d, mu, px, py, pz); }
    }
    if s.ns == 0 { return; }
    let skin = 0.04;
    let g = s.gg;
    let gm = (g - 1) as f64;
    for t in 0..s.nt {
        let (ia, ib, ic) = (s.ta[t] as usize, s.tb[t] as usize, s.tc[t] as usize);
        let (a, b, c) = (ia * 3, ib * 3, ic * 3);
        let minx = s.x[a].min(s.x[b]).min(s.x[c]) - skin; let maxx = s.x[a].max(s.x[b]).max(s.x[c]) + skin;
        let miny = s.x[a + 1].min(s.x[b + 1]).min(s.x[c + 1]) - skin; let maxy = s.x[a + 1].max(s.x[b + 1]).max(s.x[c + 1]) + skin;
        let minz = s.x[a + 2].min(s.x[b + 2]).min(s.x[c + 2]) - skin; let maxz = s.x[a + 2].max(s.x[b + 2]).max(s.x[c + 2]) + skin;
        let cl = |v: f64| -> usize { (((v + s.whalf) / s.gcell).floor()).max(0.0).min(gm) as usize };
        let (i0, i1, j0, j1) = (cl(minx), cl(maxx), cl(minz), cl(maxz));
        s.wsc += 1;
        let base = s.wsc;
        for i in i0..=i1 {
            for j in j0..=j1 {
                let len = s.grid[i * g + j].len();
                for q in 0..len {
                    let si = s.grid[i * g + j][q] as usize;
                    if s.wstamp[si] == base { continue; }
                    s.wstamp[si] = base;
                    let sd = s.stats[si];
                    if maxx < sd.mn[0] || minx > sd.mx[0] || maxy < sd.mn[1] || miny > sd.mx[1] || maxz < sd.mn[2] || minz > sd.mx[2] { continue; }
                    let m = sd.m;
                    let (ccx, ccy, ccz) = (sd.c[0], sd.c[1], sd.c[2]);
                    if sd.t == 0 {
                        let mut tv = [0.0f64; 9];
                        for k in 0..3 {
                            let p = if k == 0 { a } else if k == 1 { b } else { c };
                            let (dx, dy, dz) = (s.x[p] - ccx, s.x[p + 1] - ccy, s.x[p + 2] - ccz);
                            tv[k * 3] = m[0] * dx + m[3] * dy + m[6] * dz; tv[k * 3 + 1] = m[1] * dx + m[4] * dy + m[7] * dz; tv[k * 3 + 2] = m[2] * dx + m[5] * dy + m[8] * dz;
                        }
                        let hh = [sd.h[0] + skin, sd.h[1] + skin, sd.h[2] + skin];
                        let mut nl = [0.0f64; 3];
                        let d = tri_box(&tv, &hh, &mut nl);
                        if d <= 0.0 { continue; }
                        let mut qa = [0.0f64; 3]; let mut bw = [0.0f64; 3];
                        closest_tri(0.0, 0.0, 0.0, &tv, &mut qa, &mut bw);
                        let wx = m[0] * nl[0] + m[1] * nl[1] + m[2] * nl[2];
                        let wy = m[3] * nl[0] + m[4] * nl[1] + m[5] * nl[2];
                        let wz = m[6] * nl[0] + m[7] * nl[1] + m[8] * nl[2];
                        let cx = s.x[a] * bw[0] + s.x[b] * bw[1] + s.x[c] * bw[2];
                        let cy = s.x[a + 1] * bw[0] + s.x[b + 1] * bw[1] + s.x[c + 1] * bw[2];
                        let cz = s.x[a + 2] * bw[0] + s.x[b + 2] * bw[1] + s.x[c + 2] * bw[2];
                        contact(s, ia, ib as i32, ic as i32, bw[0], bw[1], bw[2], wx, wy, wz, d, sd.fr * 0.6, cx, cy, cz);
                    } else {
                        let ax = sd.ax;
                        let kk = (((sd.hs / 0.2).ceil() as i64) + 1).min(40) as usize;
                        let tri = [s.x[a], s.x[a + 1], s.x[a + 2], s.x[b], s.x[b + 1], s.x[b + 2], s.x[c], s.x[c + 1], s.x[c + 2]];
                        let mut bd = 1e30;
                        let (mut bq, mut bwt, mut bp) = ([0.0f64; 3], [0.0f64; 3], [0.0f64; 3]);
                        for k in 0..kk {
                            let tt = if kk > 1 { -sd.hs + 2.0 * sd.hs * k as f64 / (kk - 1) as f64 } else { 0.0 };
                            let (tx, ty, tz) = (ccx + ax[0] * tt, ccy + ax[1] * tt, ccz + ax[2] * tt);
                            let mut qa = [0.0f64; 3]; let mut bw = [0.0f64; 3];
                            let d2 = closest_tri(tx, ty, tz, &tri, &mut qa, &mut bw);
                            if d2 < bd { bd = d2; bq = qa; bwt = bw; bp = [tx, ty, tz]; }
                        }
                        let dist = bd.sqrt();
                        let dep = sd.r + skin - dist;
                        if dep <= 0.0 { continue; }
                        let (nx, ny, nz) = if dist > 1e-5 { ((bq[0] - bp[0]) / dist, (bq[1] - bp[1]) / dist, (bq[2] - bp[2]) / dist) } else { (0.0, 1.0, 0.0) };
                        contact(s, ia, ib as i32, ic as i32, bwt[0], bwt[1], bwt[2], nx, ny, nz, dep, sd.fr * 0.6, bq[0], bq[1], bq[2]);
                    }
                }
            }
        }
    }
}

#[inline(always)]
fn hcell(i: i32, j: i32, k: i32) -> usize {
    ((i.wrapping_mul(73856093) ^ j.wrapping_mul(19349663) ^ k.wrapping_mul(83492791)) & (HS as i32 - 1)) as usize
}

/// node-vs-triangle self collision with a hashed grid of triangle boxes; pairs excluded by the table JS built (sex)
fn self_collide(s: &mut State) {
    let nt = s.nt;
    if nt == 0 { return; }
    if s.s_mark > 1_000_000_000 { for e in s.s_stamp.iter_mut() { *e = 0; } s.s_mark = 0; }
    let th = s.self_th; let inv = 1.0 / s.cell_self;
    for e in s.s_head.iter_mut() { *e = -1; }
    let mut ne = 0usize;
    for t in 0..nt {
        let (a, b, c) = (s.ta[t] as usize * 3, s.tb[t] as usize * 3, s.tc[t] as usize * 3);
        let x0 = s.x[a].min(s.x[b]).min(s.x[c]) - th; let x1 = s.x[a].max(s.x[b]).max(s.x[c]) + th;
        let y0 = s.x[a + 1].min(s.x[b + 1]).min(s.x[c + 1]) - th; let y1 = s.x[a + 1].max(s.x[b + 1]).max(s.x[c + 1]) + th;
        let z0 = s.x[a + 2].min(s.x[b + 2]).min(s.x[c + 2]) - th; let z1 = s.x[a + 2].max(s.x[b + 2]).max(s.x[c + 2]) + th;
        let o = t * 6;
        s.s_bb[o] = x0; s.s_bb[o + 1] = y0; s.s_bb[o + 2] = z0; s.s_bb[o + 3] = x1; s.s_bb[o + 4] = y1; s.s_bb[o + 5] = z1;
        let (i0, i1, j0, j1, k0, k1) = ((x0 * inv).floor() as i32, (x1 * inv).floor() as i32, (y0 * inv).floor() as i32, (y1 * inv).floor() as i32, (z0 * inv).floor() as i32, (z1 * inv).floor() as i32);
        let cells = (i1 - i0 + 1) as i64 * (j1 - j0 + 1) as i64 * (k1 - k0 + 1) as i64;
        if cells > 400 { continue; }
        for i in i0..=i1 { for j in j0..=j1 { for k in k0..=k1 {
            if ne >= s.s_cap { break; }
            let h = hcell(i, j, k);
            s.s_et[ne] = t as i32; s.s_en[ne] = s.s_head[h]; s.s_head[h] = ne as i32; ne += 1;
        } } }
    }
    let th2 = th * th;
    for u in 0..s.ncol {
        let i = s.scol[u] as usize;
        let k3 = i * 3;
        let (px, py, pz) = (s.x[k3], s.x[k3 + 1], s.x[k3 + 2]);
        s.s_mark += 1;
        let mk = s.s_mark;
        let h = hcell((px * inv).floor() as i32, (py * inv).floor() as i32, (pz * inv).floor() as i32);
        let mut e = s.s_head[h];
        while e >= 0 {
            let eu = e as usize;
            let t = s.s_et[eu] as usize;
            e = s.s_en[eu];
            if s.s_stamp[t] == mk { continue; }
            s.s_stamp[t] = mk;
            if s.sex[i * nt + t] != 0 { continue; }
            let o = t * 6;
            if px < s.s_bb[o] || py < s.s_bb[o + 1] || pz < s.s_bb[o + 2] || px > s.s_bb[o + 3] || py > s.s_bb[o + 4] || pz > s.s_bb[o + 5] { continue; }
            let (a, b, c) = (s.ta[t] as usize, s.tb[t] as usize, s.tc[t] as usize);
            let (a3, b3, c3) = (a * 3, b * 3, c * 3);
            let tri = [s.x[a3], s.x[a3 + 1], s.x[a3 + 2], s.x[b3], s.x[b3 + 1], s.x[b3 + 2], s.x[c3], s.x[c3 + 1], s.x[c3 + 2]];
            let mut q = [0.0f64; 3]; let mut w = [0.0f64; 3];
            let d2 = closest_tri(px, py, pz, &tri, &mut q, &mut w);
            if d2 >= th2 { continue; }
            let d = d2.sqrt();
            let (nx, ny, nz);
            if d > 1e-6 { nx = (px - q[0]) / d; ny = (py - q[1]) / d; nz = (pz - q[2]) / d; }
            else {
                let (e0x, e0y, e0z) = (tri[3] - tri[0], tri[4] - tri[1], tri[5] - tri[2]);
                let (e1x, e1y, e1z) = (tri[6] - tri[0], tri[7] - tri[1], tri[8] - tri[2]);
                let (cx, cy, cz) = (e0y * e1z - e0z * e1y, e0z * e1x - e0x * e1z, e0x * e1y - e0y * e1x);
                let l = (cx * cx + cy * cy + cz * cz).sqrt();
                if l < 1e-12 { continue; }
                nx = cx / l; ny = cy / l; nz = cz / l;
            }
            contact2(s, i, a, b, c, w[0], w[1], w[2], nx, ny, nz, th - d);
        }
    }
}

// ------------------------------------------------------------------------------------------------ step
fn phase_beams() {
    let s = st();
    for i in 0..s.nn { let k = i * 3; s.f[k] = 0.0; s.f[k + 1] = -9.81 * s.mass[i]; s.f[k + 2] = 0.0; }
    for b in 0..s.nb {
        if s.alive[b] == 0 { continue; }
        let a3 = s.ba[b] as usize * 3; let b3 = s.bb[b] as usize * 3;
        let dx = s.x[b3] - s.x[a3]; let dy = s.x[b3 + 1] - s.x[a3 + 1]; let dz = s.x[b3 + 2] - s.x[a3 + 2];
        let l2 = dx * dx + dy * dy + dz * dz;
        if l2 < 1e-12 { continue; }
        let l = l2.sqrt(); let il = 1.0 / l;
        let (nx, ny, nz) = (dx * il, dy * il, dz * il);
        let ty = s.bt[b]; let k = s.bk[b];
        let mut rest = s.l0[b];
        if ty == 3 { rest += s.hyd[s.bhyd[b] as usize] * s.bhr[b]; }
        let ext = l - rest;
        let relv = (s.v[b3] - s.v[a3]) * nx + (s.v[b3 + 1] - s.v[a3 + 1]) * ny + (s.v[b3 + 2] - s.v[a3 + 2]) * nz;
        let mut fo = k * ext;
        let mut fd = s.bc[b] * relv;
        if ty == 2 { if ext < 0.0 { fo = 0.0; fd = 0.0; } }
        else {
            let dl = s.bdef[b];
            if fo > dl {
                let mut n0 = s.l0[b] + (fo - dl) / k * 0.85;
                if n0 > s.bl0[b] * 1.7 { n0 = s.bl0[b] * 1.7; }
                s.l0[b] = n0; fo = k * (l - n0);
            } else if fo < -dl * 0.8 {
                let mut n0 = s.l0[b] - (-fo - dl * 0.8) / k * 0.85;
                if n0 < s.bl0[b] * 0.22 { n0 = s.bl0[b] * 0.22; }
                s.l0[b] = n0; fo = k * (l - n0);
            }
            if ty == 1 {
                let ha = s.bhia[b]; let la = s.bloa[b];
                let hi = if !ha.is_nan() { ha } else { rest * (1.0 + s.blb[b]) };
                let lo = if !la.is_nan() { la } else { rest * (1.0 - s.bsb[b]) };
                if l > hi { fo += s.blk[b] * (l - hi); } else if l < lo { fo += s.blk[b] * (l - lo); }
            }
        }
        if fo > s.bstr[b] || -fo > s.bstr[b] {
            s.alive[b] = 0;
            let n = s.cnt[1] as usize;
            if n < s.nb { s.broken[n] = b as i32; s.cnt[1] += 1; }
            continue;
        }
        fo += fd;
        let (fx, fy, fz) = (fo * nx, fo * ny, fo * nz);
        s.f[a3] += fx; s.f[a3 + 1] += fy; s.f[a3 + 2] += fz; s.f[b3] -= fx; s.f[b3 + 1] -= fy; s.f[b3 + 2] -= fz;
    }
}

fn rigid_vel(s: &State) -> [f64; 9] {
    let (mut m_, mut cx, mut cy, mut cz, mut vx, mut vy, mut vz) = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    for k in 0..s.ncore {
        let i = s.core[k] as usize; let m = s.mass[i]; let j = i * 3;
        m_ += m; cx += m * s.x[j]; cy += m * s.x[j + 1]; cz += m * s.x[j + 2]; vx += m * s.v[j]; vy += m * s.v[j + 1]; vz += m * s.v[j + 2];
    }
    cx /= m_; cy /= m_; cz /= m_; vx /= m_; vy /= m_; vz /= m_;
    let (mut lx, mut ly, mut lz, mut xx, mut yy, mut zz, mut xy, mut xz, mut yz) = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    for k in 0..s.ncore {
        let i = s.core[k] as usize; let m = s.mass[i]; let j = i * 3;
        let (rx, ry, rz) = (s.x[j] - cx, s.x[j + 1] - cy, s.x[j + 2] - cz);
        let (ux, uy, uz) = (s.v[j] - vx, s.v[j + 1] - vy, s.v[j + 2] - vz);
        lx += m * (ry * uz - rz * uy); ly += m * (rz * ux - rx * uz); lz += m * (rx * uy - ry * ux);
        xx += m * rx * rx; yy += m * ry * ry; zz += m * rz * rz; xy += m * rx * ry; xz += m * rx * rz; yz += m * ry * rz;
    }
    let (ixx, iyy, izz) = (yy + zz, xx + zz, xx + yy);
    let (a, b, c, d, e, f) = (ixx, -xy, -xz, iyy, -yz, izz);
    let aa = d * f - e * e; let bc = c * e - b * f; let cc = b * e - c * d;
    let det = a * aa + b * bc + c * cc;
    let (mut wx, mut wy, mut wz) = (0.0, 0.0, 0.0);
    if det.abs() > 1e-9 {
        let dd = a * f - c * c; let ee = b * c - a * e; let ff = a * d - b * b;
        wx = (aa * lx + bc * ly + cc * lz) / det; wy = (bc * lx + dd * ly + ee * lz) / det; wz = (cc * lx + ee * ly + ff * lz) / det;
    }
    [cx, cy, cz, vx, vy, vz, wx, wy, wz]
}

fn phase_integrate(dt: f64) {
    let s = st();
    let nn = s.nn;
    if s.gdamp > 0.0 {
        let r = rigid_vel(s);
        let g = s.gdamp;
        for i in 0..nn {
            if s.gmask[i] == 0 { continue; }
            let k = i * 3;
            let (rx, ry, rz) = (s.x[k] - r[0], s.x[k + 1] - r[1], s.x[k + 2] - r[2]);
            let m = g * s.mass[i];
            s.f[k] -= m * (s.v[k] - r[3] - (r[7] * rz - r[8] * ry));
            s.f[k + 1] -= m * (s.v[k + 1] - r[4] - (r[8] * rx - r[6] * rz));
            s.f[k + 2] -= m * (s.v[k + 2] - r[5] - (r[6] * ry - r[7] * rx));
        }
    }
    if s.drag_on && s.drag_i < nn {
        let k = s.drag_i * 3;
        let mut fx = s.drag_k * (s.drag_x - s.x[k]) - 300.0 * s.v[k];
        let mut fy = s.drag_k * (s.drag_y - s.x[k + 1]) - 300.0 * s.v[k + 1];
        let mut fz = s.drag_k * (s.drag_z - s.x[k + 2]) - 300.0 * s.v[k + 2];
        let m = (fx * fx + fy * fy + fz * fz).sqrt();
        if m > s.drag_max { let q = s.drag_max / m; fx *= q; fy *= q; fz *= q; }
        s.f[k] += fx; s.f[k + 1] += fy; s.f[k + 2] += fz;
    }
    let cd = s.cdn;
    for i in 0..nn {
        let k = i * 3;
        let (vx, vy, vz) = (s.v[k], s.v[k + 1], s.v[k + 2]);
        let sp = (vx * vx + vy * vy + vz * vz).sqrt();
        let im = s.invm[i];
        let dr = cd * sp * im;
        s.v[k] = vx + (s.f[k] * im - dr * vx) * dt; s.v[k + 1] = vy + (s.f[k + 1] * im - dr * vy) * dt; s.v[k + 2] = vz + (s.f[k + 2] * im - dr * vz) * dt;
        s.x[k] += s.v[k] * dt; s.x[k + 1] += s.v[k + 1] * dt; s.x[k + 2] += s.v[k + 2] * dt;
    }
    collide(s);
    if s.self_on { self_collide(s); }
}

#[no_mangle]
pub extern "C" fn wb_step(dt: f64) {
    phase_beams();
    unsafe { forces(dt); }   // JS vehicle layer adds tyre, engine and anti-roll forces into f here
    phase_integrate(dt);
}
