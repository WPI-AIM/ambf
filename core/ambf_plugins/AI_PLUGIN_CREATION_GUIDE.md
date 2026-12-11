# AMBF plugin creation guide

This guide is for people and coding agents creating C++ plugins for AMBF. It
describes the implementation in this repository; check the current source when
using another version. Start with the [templates](PLUGIN_TEMPLATES.md) and use
the [API reference](API_QUICK_REFERENCE.md) for entry points.

## Choose the scope

| Plugin base | ADF/configuration location for `plugins` | Intended scope |
| --- | --- | --- |
| `afSimulatorPlugin` | Root of the launch configuration | Simulator, including keyboard and mouse callbacks |
| `afWorldPlugin` | Root of the world configuration | World |
| `afModelPlugin` | Root of a model/multibody ADF | One model |
| `afObjectPlugin` | Object node inside a model ADF | One object |

Use the registration macro matching the base and the configuration location.
Each macro defines the same exported C symbol, `CreatePlugin`; build each
independently registered plugin as a separate shared library. The loader does
not validate that the returned plugin type matches the configuration scope.

For example, `descriptions/world/checkered_floor.yaml` is a **model ADF**
referenced by the world's `environment` field. A `plugins` list at its root
loads model plugins; a list inside `BODY Plane` loads object plugins, provided
that `BODY Plane` is actually included in the model's `bodies` list. A world
plugin instead belongs at the root of the world configuration.

## Declare a plugin in ADF

The loader reads a sequence named `plugins`; each entry requires `name` and
`filename`. `path` is an optional directory:

```yaml
plugins:
  - name: my_world_plugin
    filename: libmy_world_plugin.so
    path: ./plugins
```

The snippet is a **world configuration root** example for Linux. For a model
plugin put the same structure at the root of a model ADF; for an object
plugin indent it under the object node. Use the actual library filename and a
matching plugin type. `name` is the plugin handle, not the C++ class or the
exported symbol.

For example, attach an object plugin to an existing rigid body in a model ADF:

```yaml
bodies:
  - BODY Plane

BODY Plane:
  name: Plane
  # Keep the other properties required by this body.
  plugins:
    - name: plane_plugin
      filename: libplane_plugin.so
      path: ./plugins
```

This is a fragment, not a complete body definition. Do not enable a body that
was intentionally excluded from `bodies` without considering the scene change.

In the normal simulator loading flow, a nonempty relative `path` is resolved
against the directory of the containing launch, world, or model configuration
file. Object plugin paths in a model are relative to that model ADF directory.
An absolute `path` is also accepted. If loading attributes through a custom
application, ensure its attribute path-resolution step is called before
creating the relevant world/model or loading plugins.

The loader searches the explicit `path` first, followed by
`afSystemPaths::getPluginsPath()`. That list draws from `AMBF_PLUGINS_PATH`
(colon-separated on Linux/macOS, semicolon-separated on Windows), or the
compiled default when the environment variable is unset or empty. If no file
is found in those directories, the loader passes `filename` to `dlopen`, which
uses the platform's dynamic-loader rules. See
[`afSystem.cpp`](../ambf_framework/afSystem.cpp) and
[`afPluginInterface.h`](../ambf_framework/afPluginInterface.h).

## Implement and build

1. Pick a template and implement the callbacks required for the task. Use
   `override`: a mismatched signature can otherwise silently hide a callback.
2. `init` must return at least `ambf::SUCCESS` (`1`) to be accepted; use
   `ambf::ERROR` (`-1`) for failure. The inherited `init` returns `-1`.
   The framework passes pointers to `init`; assign any inherited pointer
   members you need yourself.
3. Use the matching registration macro once in the library. Don't put multiple
   registration macros in a single shared library.
4. Build a **shared library**, using the same AMBF version and compatible
   dependencies as the simulator. The following is an in-tree CMake fragment,
   not a standalone project:

   ```cmake
   add_library(my_world_plugin SHARED my_world_plugin.cpp)
   target_link_libraries(my_world_plugin ${AMBF_LIBRARIES})
   ```

   It assumes the target is added beneath AMBF's `core/CMakeLists.txt`, where
   include paths and `AMBF_LIBRARIES` are defined. Add its directory with
   `add_subdirectory` in an appropriate enabled parent CMake file. The
   existing `examples` directory is currently **not** added by
   `ambf_plugins/CMakeLists.txt`; merely placing a file there won't build it.
   An external project must configure its own AMBF include paths and
   dependencies. `SHARED` is explicit so the output is loadable even if
   `BUILD_SHARED_LIBS` is off.
5. Reference the built library in the correct configuration scope. On Linux,
   check the output location and exported symbol with
   `nm -D --defined-only /path/to/libmy_world_plugin.so | grep CreatePlugin`.
   Launch with the intended configuration, verify the plugin is found and
   initialized, and exercise the intended callback. Report any build or
   runtime validation that was not possible.

## Lifecycle and safety

`graphicsUpdate()`, `physicsUpdate(double dt)`, and `reset()` are optional.
Simulator plugins also have input callbacks; world/model plugins have the
event callbacks listed in the [API reference](API_QUICK_REFERENCE.md). The
plugin managers call `close()` but currently ignore each plugin's boolean
return. Do not rely on a return value to signal cleanup failure to the manager.

Graphics and physics are driven by different simulator update paths; do not
assume callbacks run on one thread or that a graphics update precedes a physics
update. Synchronize shared state and respect the thread/context requirements
of graphics, physics, and external APIs. Treat framework-owned pointers as
non-owning; verify object lifetimes, removal events, and access timing for the
specific plugin. Avoid blocking or expensive work in update callbacks.

See the checked-in [world](examples/world_plugin/world_plugin.cpp) and
[simulator](examples/simulator_plugin/simulator_plugin.cpp) examples, and
consult [`afPluginInterface.h`](../ambf_framework/afPluginInterface.h) and
[`afPluginManager.cpp`](../ambf_framework/afPluginManager.cpp) for the current
interface. `override` makes signature mismatches compile-time errors.

## Troubleshooting

- **Library not found:** check the resolved configuration-relative directory,
  actual output filename, `AMBF_PLUGINS_PATH`, and dynamic-loader dependencies.
- **`CreatePlugin` not found:** check the registration macro and symbol export.
- **Plugin ignored after initialization:** check `init`'s return value and logs.
- **Callback never runs:** check exact `override` signatures, plugin scope,
  whether the object is instantiated, and whether that update path is running.
- **Unexpected behavior or crash:** check the ADF scope matches the library's
  base class, pointer lifetime, and concurrent access.

Parser and path-resolution sources:
[`adf_loader_1_0.cpp`](../adf_loader/version_1_0/adf_loader_1_0.cpp),
[`afAttributes.h`](../ambf_framework/afAttributes.h), and
[`afFramework.cpp`](../ambf_framework/afFramework.cpp).
