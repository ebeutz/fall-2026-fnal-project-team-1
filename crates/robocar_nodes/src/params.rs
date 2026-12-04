//! Parameter declaration shorthands.

use rclrs::{MandatoryParameter, Node, ParameterVariant};
use std::sync::Arc;

/// Declare a parameter with a default and a description. The returned handle reads the
/// live value, so `ros2 param set` (from any ROS 2 Jazzy machine on the domain) takes
/// effect without restarting the node.
pub fn declare<T>(node: &Node, name: &str, default: T, description: &str) -> anyhow::Result<Arc<MandatoryParameter<T>>>
where
    T: ParameterVariant + 'static,
{
    node.declare_parameter(name)
        .default(default)
        .description(description.to_string())
        .mandatory()
        .map(Arc::new)
        .map_err(|e| anyhow::anyhow!("parameter {name}: {e:?}"))
}

pub fn string(node: &Node, name: &str, default: &str, description: &str) -> anyhow::Result<Arc<MandatoryParameter<Arc<str>>>> {
    declare(node, name, Arc::<str>::from(default), description)
}
