//! A slow reference interpreter of the TFLite graph (`ir`), for the tests only: it follows
//! TFLite's reference kernels (NHWC, SAME padding with the odd pixel at the end, padded
//! positions ignored by MAX_POOL_2D, RESIZE_NEAREST_NEIGHBOR reading floor(out * in/out))
//! so that the converter can be checked against tract on the host, where there is no
//! TensorFlow Lite library.

use crate::ir::{Data, Graph, Op, Padding};
use crate::nd;

fn f32s(d: &Data) -> Vec<f32> {
    match d {
        Data::F32(v) => v.clone(),
        Data::I32(v) => v.iter().map(|&x| x as f32).collect(),
        Data::F16(v) => v.iter().map(|&x| half::f16::from_bits(x).to_f32()).collect(),
    }
}

fn ints(d: &Data) -> Vec<usize> {
    match d {
        Data::I32(v) => v.iter().map(|&x| x as usize).collect(),
        _ => panic!("expected an int32 tensor"),
    }
}

/// SAME: (before, output size) per dimension; VALID: (0, output size).
fn pad_out(padding: Padding, input: usize, k: usize, s: usize) -> (usize, usize) {
    match padding {
        Padding::Same => {
            let out = input.div_ceil(s);
            (((out - 1) * s + k).saturating_sub(input) / 2, out)
        }
        Padding::Valid => (0, (input - k) / s + 1),
    }
}

/// Runs the graph on its inputs; returns the outputs, as stored (NHWC for 4-D images).
pub fn run(g: &Graph, inputs: &[Vec<f32>]) -> Vec<Vec<f32>> {
    let mut vals: Vec<Option<Vec<f32>>> = g.tensors.iter().map(|t| t.data.as_ref().map(f32s)).collect();
    for (&t, v) in g.inputs.iter().zip(inputs) {
        assert_eq!(v.len(), g.tensors[t].shape.iter().product::<usize>());
        vals[t] = Some(v.clone());
    }
    for n in &g.nodes {
        let shape = |i: usize| g.tensors[n.inputs[i]].shape.clone();
        let inp = |i: usize| vals[n.inputs[i]].as_ref().expect("value not computed yet");
        let int = |i: usize| ints(g.tensors[n.inputs[i]].data.as_ref().expect("constant"));
        let oshape = g.tensors[n.outputs[0]].shape.clone();
        let outs: Vec<Vec<f32>> = match &n.op {
            Op::Conv2d { stride, padding } | Op::DepthwiseConv2d { stride, padding, .. } => {
                let (x, w, b) = (inp(0), inp(1), inp(2));
                let (xs, ws) = (shape(0), shape(1));
                let (ih, iw, ic) = (xs[1], xs[2], xs[3]);
                let (kh, kw) = (ws[1], ws[2]);
                let (pt, oh) = pad_out(*padding, ih, kh, stride[0]);
                let (pl, ow) = pad_out(*padding, iw, kw, stride[1]);
                let oc = oshape[3];
                assert_eq!(oshape, vec![xs[0], oh, ow, oc]);
                let depthwise = match n.op {
                    Op::DepthwiseConv2d { multiplier, .. } => Some(multiplier),
                    _ => None,
                };
                let mut y = vec![0f32; oshape.iter().product()];
                for bn in 0..xs[0] {
                    for oy in 0..oh {
                        for ox in 0..ow {
                            for o in 0..oc {
                                let mut acc = b[o];
                                for ky in 0..kh {
                                    let iy = (oy * stride[0] + ky) as isize - pt as isize;
                                    if iy < 0 || iy >= ih as isize {
                                        continue;
                                    }
                                    for kx in 0..kw {
                                        let ix = (ox * stride[1] + kx) as isize - pl as isize;
                                        if ix < 0 || ix >= iw as isize {
                                            continue;
                                        }
                                        let base = ((bn * ih + iy as usize) * iw + ix as usize) * ic;
                                        match depthwise {
                                            Some(m) => acc += x[base + o / m] * w[(ky * kw + kx) * oc + o],
                                            None => {
                                                let wb = ((o * kh + ky) * kw + kx) * ic;
                                                acc += (0..ic).map(|c| x[base + c] * w[wb + c]).sum::<f32>();
                                            }
                                        }
                                    }
                                }
                                y[((bn * oh + oy) * ow + ox) * oc + o] = acc;
                            }
                        }
                    }
                }
                vec![y]
            }
            Op::MaxPool2d { stride, filter, padding } | Op::AvgPool2d { stride, filter, padding } => {
                let avg = matches!(n.op, Op::AvgPool2d { .. });
                let (x, xs) = (inp(0), shape(0));
                let (ih, iw, c) = (xs[1], xs[2], xs[3]);
                let (pt, oh) = pad_out(*padding, ih, filter[0], stride[0]);
                let (pl, ow) = pad_out(*padding, iw, filter[1], stride[1]);
                let mut y = vec![if avg { 0.0 } else { f32::NEG_INFINITY }; oshape.iter().product()];
                for bn in 0..xs[0] {
                    for oy in 0..oh {
                        for ox in 0..ow {
                            let mut count = 0;
                            for ky in 0..filter[0] {
                                for kx in 0..filter[1] {
                                    let (iy, ix) = ((oy * stride[0] + ky) as isize - pt as isize, (ox * stride[1] + kx) as isize - pl as isize);
                                    if iy < 0 || ix < 0 || iy >= ih as isize || ix >= iw as isize {
                                        continue;
                                    }
                                    count += 1;
                                    for ch in 0..c {
                                        let o = &mut y[((bn * oh + oy) * ow + ox) * c + ch];
                                        let v = x[((bn * ih + iy as usize) * iw + ix as usize) * c + ch];
                                        *o = if avg { *o + v } else { o.max(v) };
                                    }
                                }
                            }
                            if avg {
                                for o in &mut y[((bn * oh + oy) * ow + ox) * c..][..c] {
                                    *o /= count.max(1) as f32;
                                }
                            }
                        }
                    }
                }
                vec![y]
            }
            Op::Pad => {
                let (x, xs, p) = (inp(0), shape(0), int(1));
                let mut y = vec![0f32; oshape.iter().product()];
                let (ost, ist) = (nd::strides(&oshape), nd::strides(&xs));
                for (i, &v) in x.iter().enumerate() {
                    let at: usize = (0..xs.len()).map(|d| (i / ist[d] % xs[d] + p[2 * d]) * ost[d]).sum();
                    y[at] = v;
                }
                vec![y]
            }
            // The float16 values were widened when the constants were read.
            Op::Dequantize => vec![inp(0).clone()],
            Op::Logistic => vec![inp(0).iter().map(|&v| 1.0 / (1.0 + (-v).exp())).collect()],
            Op::Add | Op::Sub | Op::Mul | Op::Div => {
                let f = match n.op {
                    Op::Add => |a: f32, b: f32| a + b,
                    Op::Sub => |a: f32, b: f32| a - b,
                    Op::Mul => |a: f32, b: f32| a * b,
                    _ => |a: f32, b: f32| a / b,
                };
                let (v, s) = nd::binary(inp(0), &shape(0), inp(1), &shape(1), f).unwrap();
                assert_eq!(s, oshape);
                vec![v]
            }
            Op::Concat { axis } => {
                let parts: Vec<(&[f32], Vec<usize>)> = (0..n.inputs.len()).map(|i| (&inp(i)[..], shape(i))).collect();
                let p: Vec<(&[f32], &[usize])> = parts.iter().map(|(v, s)| (*v, &s[..])).collect();
                let (v, s) = nd::concat(&p, *axis).unwrap();
                assert_eq!(s, oshape);
                vec![v]
            }
            Op::Split { .. } => {
                let (x, xs, axis) = (inp(1), shape(1), int(0)[0]);
                let mut begin = vec![0; xs.len()];
                n.outputs
                    .iter()
                    .map(|&o| {
                        let count = g.tensors[o].shape.clone();
                        let v = nd::strided(x, &xs, &begin, &vec![1; xs.len()], &count);
                        begin[axis] += count[axis];
                        v
                    })
                    .collect()
            }
            Op::StridedSlice => {
                let (b, e, s) = (int(1), int(2), int(3));
                let count: Vec<usize> = (0..b.len()).map(|d| (e[d] - b[d]).div_ceil(s[d])).collect();
                assert_eq!(count, oshape);
                vec![nd::strided(inp(0), &shape(0), &b, &s, &count)]
            }
            Op::ResizeNearest => {
                let (x, xs) = (inp(0), shape(0));
                let (oh, ow) = (oshape[1], oshape[2]);
                let (sy, sx) = (xs[1] as f32 / oh as f32, xs[2] as f32 / ow as f32);
                let c = xs[3];
                let mut y = Vec::with_capacity(oshape.iter().product());
                for bn in 0..xs[0] {
                    for oy in 0..oh {
                        let iy = ((oy as f32 * sy).floor() as usize).min(xs[1] - 1);
                        for ox in 0..ow {
                            let ix = ((ox as f32 * sx).floor() as usize).min(xs[2] - 1);
                            let at = ((bn * xs[1] + iy) * xs[2] + ix) * c;
                            y.extend_from_slice(&x[at..at + c]);
                        }
                    }
                }
                vec![y]
            }
            Op::Reshape => {
                assert_eq!(int(1), oshape);
                vec![inp(0).clone()]
            }
            Op::Transpose => {
                let (v, s) = nd::transpose(inp(0), &shape(0), &int(1));
                assert_eq!(s, oshape);
                vec![v]
            }
            Op::BatchMatMul => {
                let (sa, sb) = (shape(0), shape(1));
                let r = sa.len();
                let (m, k, nn) = (sa[r - 2], sa[r - 1], sb[r - 1]);
                let batch = &oshape[..r - 2];
                let ia = nd::broadcast_index(&sa[..r - 2], batch);
                let ib = nd::broadcast_index(&sb[..r - 2], batch);
                let (a, b) = (inp(0), inp(1));
                let mut y = Vec::with_capacity(oshape.iter().product());
                for (&ba, &bb) in ia.iter().zip(&ib) {
                    for i in 0..m {
                        for j in 0..nn {
                            y.push((0..k).map(|t| a[(ba * m + i) * k + t] * b[(bb * k + t) * nn + j]).sum());
                        }
                    }
                }
                vec![y]
            }
            Op::Softmax => {
                let last = *oshape.last().unwrap();
                let mut y = inp(0).clone();
                for row in y.chunks_mut(last) {
                    let max = row.iter().fold(f32::NEG_INFINITY, |a, &b| a.max(b));
                    row.iter_mut().for_each(|v| *v = (*v - max).exp());
                    let sum: f32 = row.iter().sum();
                    row.iter_mut().for_each(|v| *v /= sum);
                }
                vec![y]
            }
        };
        for (&o, v) in n.outputs.iter().zip(outs) {
            assert_eq!(v.len(), g.tensors[o].shape.iter().product::<usize>(), "{:?}", n.op);
            vals[o] = Some(v);
        }
    }
    g.outputs.iter().map(|&t| vals[t].clone().unwrap()).collect()
}
