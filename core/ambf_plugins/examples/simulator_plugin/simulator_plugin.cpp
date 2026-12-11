#include "afLogger.h"
#include <afFramework.h>

using namespace ambf;

class afTestSimulatorPlugin: public afSimulatorPlugin{
    int init(int, char**, const afWorldPtr a_afWorld) override{
        m_worldPtr = a_afWorld;
        return SUCCESS;
    }
    void keyboardUpdate(GLFWwindow*, int a_key, int, int, int) override{
        AF_INFO("KEYBOARD INPUT RECEIVED FOR SIMULATION PLUGIN: %d", a_key);
    }
    void mouseBtnsUpdate(GLFWwindow*, int, int, int) override{}
    void mousePosUpdate(GLFWwindow*, double, double) override{}
    void mouseScrollUpdate(GLFWwindow*, double, double) override{}
    void graphicsUpdate() override{}
    void physicsUpdate(double) override{}
    void reset() override{}
    bool close() override{return 0;}
};


AF_REGISTER_SIMULATOR_PLUGIN(afTestSimulatorPlugin)
