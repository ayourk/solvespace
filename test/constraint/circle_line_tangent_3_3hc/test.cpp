#include "harness.h"

// [HobbyCAD] Circle-line tangent, and the 3.3hc files that saved it under
// the fork's old number (135) before upstream's #1828 gave it 126.

TEST_CASE(normal_roundtrip) {
    CHECK_LOAD("normal.slvs");
    CHECK_SAVE("normal.slvs");
}

TEST_CASE(normal_migrate_from_v3_3hc) {
    CHECK_LOAD("normal_v3_3hc.slvs");
    CHECK_SAVE("normal.slvs");
}
