mod onnx;
#[cfg(test)]
mod dump {
    #[test]
    fn dump() {
        let b = std::fs::read("/tmp/claude-0/s/985825505722/scratchpad/model/yolo26n_384x640.onnx").unwrap();
        let g = super::onnx::parse(&b).unwrap();
        println!("opset {} inputs {:?} outputs {:?}", g.opset, g.inputs, g.outputs);
        let mut c = std::collections::BTreeMap::new();
        for n in &g.nodes { *c.entry(n.op_type.clone()).or_insert(0) += 1; }
        println!("{c:?}");
        for n in &g.nodes {
            let attrs: Vec<String> = n.attribute.iter().map(|a| format!("{}={:?}{}{}", a.name, a.ints, a.i, String::from_utf8_lossy(&a.s))).collect();
            let ins: Vec<String> = n.input.iter().map(|i| match g.consts.get(i) { Some(k) if k.len() <= 8 => format!("C{:?}{:?}", k.shape, k.data), Some(k) => format!("C{:?}", k.shape), None => i.clone() }).collect();
            println!("{} {:?} -> {:?} {:?}", n.op_type, ins, n.output, attrs);
        }
    }
}
