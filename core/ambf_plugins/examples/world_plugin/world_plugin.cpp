#include "afLogger.h"
#include <afFramework.h>

using namespace ambf;

class afTestWorldPlugin: public afWorldPlugin{
    int init(const afWorldPtr a_afWorld, const afWorldAttribsPtr a_worldAttribs) override{
        m_worldPtr = a_afWorld;
        a_attribs = a_worldAttribs;
        return SUCCESS;
    }
    void graphicsUpdate() override{}
    void physicsUpdate(double) override{
        AF_INFO("UPDATE FROM PLUGIN CALLED");
        AF_INFO("Number of objects %zu", m_worldPtr->getRigidBodyMap()->size());

        for (afBaseObjectMap::iterator i = m_worldPtr->getRigidBodyMap()->begin() ; i != m_worldPtr->getRigidBodyMap()->end() ; ++i){
            AF_INFO(": %s", i->second->getQualifiedName().c_str());
        }
    }
    void reset() override{}
    bool close() override{return 0;}
};


AF_REGISTER_WORLD_PLUGIN(afTestWorldPlugin)
