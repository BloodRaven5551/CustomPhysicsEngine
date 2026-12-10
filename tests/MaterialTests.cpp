
#include <cassert>
#include <stdexcept>
#include <iostream>

#include "Physics/Material.h"

int main()
{
    // Test 1: Existing material properties.
    Material material(0.8f, 0.6f, 0.4f);

    assert(material.getRestitution() == 0.8f);
    assert(material.getStaticFriction() == 0.6f);
    assert(material.getDynamicFriction() == 0.4f);

    // Test 2: Default rolling resistance.
    assert(material.getRollingResistance() == 0.0f);

    // Test 3: Constructor sets rolling resistance.
    Material rollingMaterial(0.8f, 0.6f, 0.4f, 0.05f);

    assert(rollingMaterial.getRollingResistance() == 0.05f);

    // Test 4: Update existing material properties.
    material.setRestitution(0.5f);
    assert(material.getRestitution() == 0.5f);

    material.setStaticFriction(0.8f);
    assert(material.getStaticFriction() == 0.8f);

    material.setDynamicFriction(0.7f);
    assert(material.getDynamicFriction() == 0.7f);

    // Test 5: Update rolling resistance.
    material.setRollingResistance(0.1f);
    assert(material.getRollingResistance() == 0.1f);

    // Test 6: Invalid friction configuration.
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

    // Test 7: Negative rolling resistance in constructor.
    exceptionThrown = false;

    try
    {
        Material invalid(0.5f, 0.6f, 0.4f, -0.1f);
    }
    catch (const std::invalid_argument&)
    {
        exceptionThrown = true;
    }

    assert(exceptionThrown);

    // Test 8: Negative rolling resistance in setter.
    exceptionThrown = false;

    try
    {
        material.setRollingResistance(-0.1f);
    }
    catch (const std::invalid_argument&)
    {
        exceptionThrown = true;
    }

    assert(exceptionThrown);

    std::cout << "All material tests passed!" << std::endl;

    return 0;
}
