#include "tf_nodes.h"

#include <godot_cpp/godot.hpp>

using namespace godot;

void initialize_tf_module(ModuleInitializationLevel p_level) {
	if (p_level == MODULE_INITIALIZATION_LEVEL_SCENE) {
		ClassDB::register_class<TfPublisherROS>();
		ClassDB::register_class<TfSubscriberROS>();
		ClassDB::register_class<GodotClockSource>();
	}
}

void uninitialize_tf_module(ModuleInitializationLevel p_level) {
	if (p_level == MODULE_INITIALIZATION_LEVEL_SCENE) {
	}
}

extern "C" {

GDExtensionBool GDE_EXPORT tf_library_init(
		GDExtensionInterfaceGetProcAddress p_get_proc_address,
		const GDExtensionClassLibraryPtr p_library,
		GDExtensionInitialization *r_initialization) {
	GDExtensionBinding::InitObject init_obj(p_get_proc_address, p_library, r_initialization);
	init_obj.register_initializer(initialize_tf_module);
	init_obj.register_terminator(uninitialize_tf_module);
	init_obj.set_minimum_library_initialization_level(MODULE_INITIALIZATION_LEVEL_SCENE);
	return init_obj.init();
}

} // extern "C"