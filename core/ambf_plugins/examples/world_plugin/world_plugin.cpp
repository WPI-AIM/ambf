#include "afLogger.h"
#include <afFramework.h>

using namespace ambf;

class afTestWorldPlugin: public afWorldPlugin{
    virtual int init(const afWorldPtr a_afWorld, const afWorldAttribsPtr a_worldAttribs){return 1;}
    virtual void graphicsUpdate(){}
    virtual void physicsUpdate(const afWorldPtr a_afWorld){
        AF_INFO("UPDATE FROM PLUGIN CALLED");
        AF_INFO("Number of objects %zu", a_afWorld->getRigidBodyMap()->size());
//        std::cerr << "Number of objects " << a_afWorld->getAFRigidBodies().size() << std::endl;

        for (afBaseObjectMap::iterator i = a_afWorld->getRigidBodyMap()->begin() ; i != a_afWorld->getRigidBodyMap()->end() ; ++i){
            AF_INFO(": %s", i->second->getQualifiedName().c_str());
        }
    }
    virtual void reset(){}
    virtual bool close(){return 0;}
};


AF_REGISTER_WORLD_PLUGIN(afTestWorldPlugin)
