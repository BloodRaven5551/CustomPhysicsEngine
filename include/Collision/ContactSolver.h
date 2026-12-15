
#pragma once

#include "Collision/Contact.h"

class ContactSolver
{
public:
    static void prepareContact(
        Contact& contact,
        const Vector2& gravity,
        float deltaTime
    );

    static void warmStart(Contact& contact);

    static void solveNormalImpulse(Contact& contact);
    static void solveNormalImpulsePair(Contact& contactA, Contact& contactB);
    static void solveFrictionImpulse(Contact& contact);
    static void correctPosition(Contact& contact);
};
