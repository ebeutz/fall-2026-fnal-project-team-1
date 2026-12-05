use tract_onnx::prelude::*;
fn main() -> TractResult<()> {
    let p = std::env::args().nth(1).unwrap();
    let m = tract_onnx::onnx().model_for_path(&p)?;
    for o in m.input_outlets()? { println!("in {:?}", m.outlet_fact(*o)?); }
    for o in m.output_outlets()? { println!("out {:?}", m.outlet_fact(*o)?); }
    let proto = tract_onnx::onnx().proto_model_for_path(&p)?;
    for p in &proto.metadata_props { println!("meta {} = {}", p.key, &p.value[..p.value.len().min(300)]); }
    let mut ops = std::collections::BTreeMap::<String, usize>::new();
    for n in &proto.graph.as_ref().unwrap().node { *ops.entry(n.op_type.clone()).or_default() += 1; }
    println!("ops {ops:?} total {}", proto.graph.as_ref().unwrap().node.len());
    println!("opset {:?} ir {} producer {} {}", proto.opset_import.iter().map(|o| (o.domain.clone(), o.version)).collect::<Vec<_>>(), proto.ir_version, proto.producer_name, proto.producer_version);
    for i in &proto.graph.as_ref().unwrap().input { println!("graph input {:?}", i); }
    for i in &proto.graph.as_ref().unwrap().output { println!("graph output {:?}", i); }
    // attributes of interest
    for n in &proto.graph.as_ref().unwrap().node { if matches!(n.op_type.as_str(), "Resize"|"TopK"|"GatherElements"|"Gather"|"ReduceMax"|"ArgMax"|"Split"|"Slice"|"Softmax"|"Mod"|"Div"|"Cast"|"Einsum") { println!("node {} {} in {:?} out {:?} attrs {:?}", n.op_type, n.name, n.input, n.output, n.attribute.iter().map(|a| (a.name.clone(), a.i, a.f, a.ints.clone(), String::from_utf8_lossy(&a.s).to_string())).collect::<Vec<_>>()); } }
    let t = std::time::Instant::now();
    let m = m.into_optimized()?.into_runnable()?;
    println!("optimized in {:?}", t.elapsed());
    let x: Tensor = tract_ndarray::Array4::<f32>::zeros((1,3,384,640)).into();
    let t = std::time::Instant::now();
    let r = m.run(tvec!(x.into()))?;
    println!("run {:?} {:?}", t.elapsed(), r[0].shape());
    Ok(())
}
