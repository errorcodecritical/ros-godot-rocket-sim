class_name TfFrame
extends Node3D
## Marks this node as a TF frame. TfPublisherROS / TfSubscriberROS read `frame_id`
## from the nodes referenced by their parent_node_path / child_node_path.

@export var frame_id: String = ""
