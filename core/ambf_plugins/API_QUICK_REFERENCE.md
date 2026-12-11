# AMBF plugin API quick reference

The authoritative interface is
[`afPluginInterface.h`](../ambf_framework/afPluginInterface.h). Include
`<afFramework.h>` when accessing world, model, or object methods. Pointer
typedefs and callbacks are in namespace `ambf`.

## Plugin callbacks

All four plugin types expose:

```cpp
void graphicsUpdate();
void physicsUpdate(double dt);
void reset();
bool close();
```

Use `override` when implementing a callback. `close()` is called by plugin
managers, which currently ignore its return value. The default methods are
no-ops except that `close()` returns `false`.

Initialization signatures and registration:

| Base | `init` signature | Registration |
| --- | --- | --- |
| `afSimulatorPlugin` | `int init(int argc, char** argv, const afWorldPtr world)` | `AF_REGISTER_SIMULATOR_PLUGIN(Class)` |
| `afWorldPlugin` | `int init(const afWorldPtr world, const afWorldAttribsPtr attributes)` | `AF_REGISTER_WORLD_PLUGIN(Class)` |
| `afModelPlugin` | `int init(const afModelPtr model, const afModelAttribsPtr attributes)` | `AF_REGISTER_MODEL_PLUGIN(Class)` |
| `afObjectPlugin` | `int init(const afBaseObjectPtr object, const afBaseObjectAttribsPtr attributes)` | `AF_REGISTER_OBJECT_PLUGIN(Class)` |

The manager accepts an `init` result >= `SUCCESS` (1); `ERROR` is -1.
Inherited pointer members (`m_worldPtr`, `m_modelPtr`, `m_objectPtr`, and
`a_attribs`, depending on type) are not assigned by the base `init`; assign
them if needed. The pointer typedefs' `const` qualifies the pointer parameter,
not the pointed-to object.

Simulator-specific callbacks:

```cpp
void keyboardUpdate(GLFWwindow*, int key, int scancode, int action, int mods);
void mouseBtnsUpdate(GLFWwindow*, int button, int action, int mods);
void mousePosUpdate(GLFWwindow*, double x, double y);
void mouseScrollUpdate(GLFWwindow*, double x, double y);
```

World-specific callbacks:

```cpp
void onModelAdd(const afModelPtr model);
void onModelRemoval(const afModelPtr model);
void onObjectAdd(const afBaseObjectPtr object);
void onObjectRemoval(const afBaseObjectPtr object);
```

Model-specific callbacks:

```cpp
void onObjectAdd(const afBaseObjectPtr object);
void onObjectRemoval(const afBaseObjectPtr object);
```

Inspect the corresponding call sites before relying on event timing or
coverage. Do not assume events replay objects that already existed at `init`.

## World, model, and object entry points

[`afFramework.h`](../ambf_framework/afFramework.h) defines these APIs:

- `afWorld` and `afModel` expose `getRigidBody(name)` and
  `getRigidBodyMap()` through `afObjectManager`. A lookup may return null;
  names and namespaces must match the loaded scene.
- `afWorld` also exposes `getModel(name)`.
- `afBaseObject` exposes `getName()`, `getQualifiedName()`, `getLocalPos()`,
  `getLocalRot()`, `getLocalTransform()`, and `getGlobalTransform()`.
  `getLocalRot()` returns `cMatrix3d`, not `cRotationMatrix`.
- `afRigidBody` derives from `afInertialObject`, which exposes
  `applyForce(const cVector3d&, const cVector3d& offset)`, `applyTorque`, and
  `getMass()`. These are **not** generic `afBaseObject` methods; establish
  the concrete type before using them.
- `afModel::getWorldPtr()` returns the owning world pointer.

The attributes passed to `init` contain parsed configuration and specification
data. The plugin-list parser itself extracts `name`, `filename`, and `path`;
do not assume arbitrary plugin-specific keys are automatically mapped to
fields. Inspect [`afAttributes.h`](../ambf_framework/afAttributes.h) and the
ADF loader for the relevant scope before implementing custom configuration.

## Logging

[`afLogger.h`](../ambf_framework/afLogger.h) provides printf-style macros:

```cpp
AF_INFO("Plugin started");
AF_WARN("Missing object: %s", name.c_str());
AF_ERROR("Plugin initialization failed");
```

Check the definitions when targeting a different AMBF version.
