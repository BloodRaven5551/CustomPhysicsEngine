#include <cassert>
#include <stdexcept>

#include "Physics/Material.h"

int main()
{
    Material material(0.8f, 0.6f, 0.4f);

    assert(material.getRestitution() == 0.8f);
    assert(material.getStaticFriction() == 0.6f);
    assert(material.getDynamicFriction() == 0.4f);

    material.setRestitution(0.5f);
    assert(material.getRestitution() == 0.5f);

    material.setStaticFriction(0.8f);
    assert(material.getStaticFriction() == 0.8f);

    material.setDynamicFriction(0.7f);
    assert(material.getDynamicFriction() == 0.7f);

    bool exceptionThrown = false;

    try
    {
        Material invalid(0.5f, 0.3f, 0.5f);
    }
    catch (const std::invalid_argument&)
    {
        exceptionThrown = true;
    }

    assert(exceptionThrown);

    return 0;
}