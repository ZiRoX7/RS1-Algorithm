#pragma once

#include "cube_structure/cube_movements.hpp"
#include <vector>
#include <string>

namespace pll {

struct PLLCase {
    std::string name;
    std::vector<Move> moves;
};

// Edge permutation only
extern const PLLCase H_PERM;
extern const PLLCase Z_PERM;
extern const PLLCase UA_PERM;
extern const PLLCase UB_PERM;

// Corner permutation only
extern const PLLCase AA_PERM;
extern const PLLCase AB_PERM;
extern const PLLCase E_PERM;

// Both corner and edge permutation
extern const PLLCase F_PERM;
extern const PLLCase GA_PERM;
extern const PLLCase GB_PERM;
extern const PLLCase GC_PERM;
extern const PLLCase GD_PERM;
extern const PLLCase JA_PERM;
extern const PLLCase JB_PERM;
extern const PLLCase NA_PERM;
extern const PLLCase NB_PERM;
extern const PLLCase RA_PERM;
extern const PLLCase RB_PERM;
extern const PLLCase T_PERM;
extern const PLLCase V_PERM;
extern const PLLCase Y_PERM;

} // namespace pll
