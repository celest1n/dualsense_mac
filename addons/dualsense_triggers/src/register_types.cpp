#include "register_types.h"
#include "dualsense_triggers.h"

#include <gdextension_interface.h>
#include <godot_cpp/core/defs.hpp>
#include <godot_cpp/godot.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

using namespace godot;

void initialize_dualsense_triggers_module(ModuleInitializationLevel p_level) {
    if (p_level != MODULE_INITIALIZATION_LEVEL_SCENE) {
        return;
    }
    // NOTE: the tutorial step listed `GDREGISTER_CLASS(DualSenseTriggers)`,
    // which is not a real godot-cpp macro. The correct call is:
    ClassDB::register_class<DualSenseTriggers>();
}

void uninitialize_dualsense_triggers_module(ModuleInitializationLevel p_level) {
    if (p_level != MODULE_INITIALIZATION_LEVEL_SCENE) {
        return;
    }
    // NOTE: godot-cpp's ClassDB has no unregister_class; the static godot-cpp
    // library handles teardown, so the terminator only needs to be a no-op log.
    UtilityFunctions::print("uninitialize_dualsense_triggers_module");
}

extern "C" {

GDExtensionBool GDE_EXPORT dualsense_triggers_library_init(
    GDExtensionInterfaceGetProcAddress p_get_proc_address,
    const GDExtensionClassLibraryPtr p_library,
    GDExtensionInitialization *r_initialization) {
    godot::GDExtensionBinding::InitObject init_obj(p_get_proc_address, p_library, r_initialization);
    init_obj.register_initializer(initialize_dualsense_triggers_module);
    init_obj.register_terminator(uninitialize_dualsense_triggers_module);
    init_obj.set_minimum_library_initialization_level(MODULE_INITIALIZATION_LEVEL_SCENE);
    return init_obj.init();
}

} // extern "C"
