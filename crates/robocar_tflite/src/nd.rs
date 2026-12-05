//! Small n-dimensional array helpers on flat row-major data, shared by the converter
//! (constant folding, weight layouts) and the test interpreter.

pub fn strides(shape: &[usize]) -> Vec<usize> {
    let mut s = vec![1; shape.len()];
    for i in (0..shape.len().saturating_sub(1)).rev() {
        s[i] = s[i + 1] * shape[i + 1];
    }
    s
}

/// Numpy broadcasting: shapes aligned at the last axis, size-1 dims stretch.
pub fn broadcast_shape(a: &[usize], b: &[usize]) -> Result<Vec<usize>, String> {
    let r = a.len().max(b.len());
    (0..r)
        .map(|i| {
            let da = if i + a.len() >= r { a[i + a.len() - r] } else { 1 };
            let db = if i + b.len() >= r { b[i + b.len() - r] } else { 1 };
            match (da, db) {
                _ if da == db => Ok(da),
                (1, d) | (d, 1) => Ok(d),
                _ => Err(format!("cannot broadcast {a:?} with {b:?}")),
            }
        })
        .collect()
}

/// The strides with which `shape` is read when broadcast to `out` (0 on stretched dims).
fn broadcast_strides(shape: &[usize], out: &[usize]) -> Vec<usize> {
    let st = strides(shape);
    let off = out.len() - shape.len();
    (0..out.len()).map(|i| if i < off || shape[i - off] == 1 { 0 } else { st[i - off] }).collect()
}

/// For every element of `out` (row-major), its index into a tensor of `shape` broadcast to it.
pub fn broadcast_index(shape: &[usize], out: &[usize]) -> Vec<usize> {
    let st = broadcast_strides(shape, out);
    let n: usize = out.iter().product();
    let mut idx = Vec::with_capacity(n);
    let mut pos = vec![0usize; out.len()];
    for _ in 0..n {
        idx.push(pos.iter().zip(&st).map(|(p, s)| p * s).sum());
        for d in (0..out.len()).rev() {
            pos[d] += 1;
            if pos[d] < out[d] {
                break;
            }
            pos[d] = 0;
        }
    }
    idx
}

pub fn binary<T: Copy>(a: &[T], ash: &[usize], b: &[T], bsh: &[usize], f: impl Fn(T, T) -> T) -> Result<(Vec<T>, Vec<usize>), String> {
    let out = broadcast_shape(ash, bsh)?;
    let (ia, ib) = (broadcast_index(ash, &out), broadcast_index(bsh, &out));
    Ok((ia.iter().zip(&ib).map(|(&i, &j)| f(a[i], b[j])).collect(), out))
}

/// out dim i = in dim perm[i].
pub fn transpose<T: Copy>(data: &[T], shape: &[usize], perm: &[usize]) -> (Vec<T>, Vec<usize>) {
    let out: Vec<usize> = perm.iter().map(|&p| shape[p]).collect();
    let st = strides(shape);
    let pst: Vec<usize> = perm.iter().map(|&p| st[p]).collect();
    let n = data.len();
    let mut v = Vec::with_capacity(n);
    let mut pos = vec![0usize; out.len()];
    for _ in 0..n {
        v.push(data[pos.iter().zip(&pst).map(|(p, s)| p * s).sum::<usize>()]);
        for d in (0..out.len()).rev() {
            pos[d] += 1;
            if pos[d] < out[d] {
                break;
            }
            pos[d] = 0;
        }
    }
    (v, out)
}

/// Elements begin[i], begin[i] + step[i], ... (count[i] of them) along every axis.
pub fn strided<T: Copy>(data: &[T], shape: &[usize], begin: &[usize], step: &[usize], count: &[usize]) -> Vec<T> {
    let st = strides(shape);
    let n: usize = count.iter().product();
    let mut v = Vec::with_capacity(n);
    let mut pos = vec![0usize; shape.len()];
    for _ in 0..n {
        v.push(data[(0..shape.len()).map(|d| (begin[d] + pos[d] * step[d]) * st[d]).sum::<usize>()]);
        for d in (0..shape.len()).rev() {
            pos[d] += 1;
            if pos[d] < count[d] {
                break;
            }
            pos[d] = 0;
        }
    }
    v
}

/// Joins tensors along `axis`; all other dims must agree.
pub fn concat<T: Copy>(parts: &[(&[T], &[usize])], axis: usize) -> Result<(Vec<T>, Vec<usize>), String> {
    let mut out = parts[0].1.to_vec();
    out[axis] = 0;
    for (_, s) in parts {
        if s.len() != out.len() || (0..s.len()).any(|d| d != axis && s[d] != out[d]) {
            return Err(format!("concat: shapes do not match ({s:?} vs {out:?})"));
        }
        out[axis] += s[axis];
    }
    let outer: usize = out[..axis].iter().product();
    let mut v = Vec::with_capacity(out.iter().product());
    for o in 0..outer {
        for (d, s) in parts {
            let inner: usize = s[axis..].iter().product();
            v.extend_from_slice(&d[o * inner..(o + 1) * inner]);
        }
    }
    Ok((v, out))
}
