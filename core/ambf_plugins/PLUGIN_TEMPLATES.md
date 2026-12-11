# AMBF plugin templates

Each C++ block below is a separate source file and must be built as its own
shared library. These minimal templates use the current interface and do not
perform work; add only the callbacks and headers your plugin needs. See the
[creation guide](AI_PLUGIN_CREATION_GUIDE.md) for CMake integration, loading,
path resolution, and runtime validation.

## Simulator plugin

```cpp
#include <afPluginInterface.h>

class MySimulatorPlugin : public ambf::afSimulatorPlugin {
public:
    int init(int, char**, const ambf::afWorldPtr world) override {
        m_worldPtr = world;
        return ambf::SUCCESS;
    }

    void physicsUpdate(double dt) override {
        (void)dt;
    }
};

AF_REGISTER_SIMULATOR_PLUGIN(MySimulatorPlugin)
```

## World plugin

```cpp
#include <afPluginInterface.h>

class MyWorldPlugin : public ambf::afWorldPlugin {
public:
    int init(const ambf::afWorldPtr world,
             const ambf::afWorldAttribsPtr attributes) override {
        m_worldPtr = world;
        a_attribs = attributes;
        return ambf::SUCCESS;
    }

    void physicsUpdate(double dt) override {
        (void)dt;
    }
};

AF_REGISTER_WORLD_PLUGIN(MyWorldPlugin)
```

## Model plugin

```cpp
#include <afPluginInterface.h>

class MyModelPlugin : public ambf::afModelPlugin {
public:
    int init(const ambf::afModelPtr model,
             const ambf::afModelAttribsPtr attributes) override {
        m_modelPtr = model;
        a_attribs = attributes;
        return ambf::SUCCESS;
    }

    void physicsUpdate(double dt) override {
        (void)dt;
    }
};

AF_REGISTER_MODEL_PLUGIN(MyModelPlugin)
```

## Object plugin

```cpp
#include <afPluginInterface.h>

class MyObjectPlugin : public ambf::afObjectPlugin {
public:
    int init(const ambf::afBaseObjectPtr object,
             const ambf::afBaseObjectAttribsPtr attributes) override {
        m_objectPtr = object;
        a_attribs = attributes;
        return ambf::SUCCESS;
    }

    void physicsUpdate(double dt) override {
        (void)dt;
    }
};

AF_REGISTER_OBJECT_PLUGIN(MyObjectPlugin)
```

To call methods on world, model, or object pointers, include `<afFramework.h>`
instead of relying on the forward declarations in `<afPluginInterface.h>`.
Implement `close()` only when cleanup is needed; its return value is currently
ignored by the managers.
