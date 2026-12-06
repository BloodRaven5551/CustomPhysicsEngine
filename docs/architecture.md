CustomPhysicsEngine/
│
├── CMakeLists.txt
├── README.md
├── .gitignore
│
├── include/
│   ├── Math/
|   |    |── Vector2
│   ├── Physics/
│   ├── Collision/
│   └── Renderer/
│
├── src/
│   └── main.cpp
│
├── tests/
│
└── docs/
    ├── architecture.md
    ├── physics-concepts.md
    └── roadmap.md


### Vector2

The Vector2 class represents 2D vectors and currently supports:
- Vector addition and subtraction
- Scalar multiplication
- Magnitude and normalization
- Dot product
- Distance between vectors

Implementation:
- Header: include/Math/Vector2.h
- Source: src/Math/Vector2.cpp
- Tests: tests/Vector2Tests.cpp