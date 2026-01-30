#include "cube_algorithm/pll_algorithms.hpp"

namespace pll {

// Edge permutation only
const PLLCase H_PERM = {
    "H",
    {Move::R, Move::L, Move::U2, Move::R_PRIME, Move::L_PRIME,
     Move::F_PRIME, Move::B_PRIME, Move::U2, Move::F, Move::B}
};

const PLLCase Z_PERM = {
    "Z",
    {Move::R_PRIME, Move::U_PRIME, Move::R_PRIME, Move::F, Move::R, Move::F_PRIME,
     Move::U, Move::R, Move::U_PRIME, Move::R_PRIME, Move::U_PRIME, Move::F_PRIME,
     Move::U, Move::F, Move::R}
};

const PLLCase UA_PERM = {
    "Ua",
    {Move::R, Move::U_PRIME, Move::R, Move::U, Move::R, Move::U, Move::R,
     Move::U_PRIME, Move::R_PRIME, Move::U_PRIME, Move::R2}
};

const PLLCase UB_PERM = {
    "Ub",
    {Move::R2, Move::U, Move::R, Move::U, Move::R_PRIME, Move::U_PRIME,
     Move::R_PRIME, Move::U_PRIME, Move::R_PRIME, Move::U, Move::R_PRIME}
};

// Corner permutation only
const PLLCase AA_PERM = {
    "Aa",
    {Move::R_PRIME, Move::F, Move::R_PRIME, Move::B2, Move::R, Move::F_PRIME,
     Move::R_PRIME, Move::B2, Move::R2}
};

const PLLCase AB_PERM = {
    "Ab",
    {Move::R2, Move::B2, Move::R, Move::F, Move::R_PRIME, Move::B2,
     Move::R, Move::F_PRIME, Move::R}
};

const PLLCase E_PERM = {
    "E",
    {Move::L, Move::F, Move::R, Move::F_PRIME, Move::L_PRIME, Move::F,
     Move::R_PRIME, Move::F_PRIME, Move::L, Move::F, Move::R_PRIME, Move::F_PRIME,
     Move::L_PRIME, Move::F, Move::R, Move::F_PRIME}
};

// Both corner and edge permutation
const PLLCase F_PERM = {
    "F",
    {Move::R_PRIME, Move::U, Move::R, Move::U_PRIME, Move::R2, Move::F_PRIME,
     Move::U_PRIME, Move::F, Move::U, Move::R, Move::F, Move::R_PRIME,
     Move::F_PRIME, Move::R2}
};

const PLLCase GA_PERM = {
    "Ga",
    {Move::R2, Move::U, Move::R_PRIME, Move::U, Move::R_PRIME, Move::U_PRIME,
     Move::R, Move::U_PRIME, Move::R2, Move::U_PRIME, Move::D, Move::R_PRIME,
     Move::U, Move::R, Move::D_PRIME}
};

const PLLCase GB_PERM = {
    "Gb",
    {Move::R_PRIME, Move::U_PRIME, Move::R, Move::U, Move::D_PRIME, Move::R2,
     Move::U, Move::R_PRIME, Move::U, Move::R, Move::U_PRIME, Move::R,
     Move::U_PRIME, Move::R2, Move::D}
};

const PLLCase GC_PERM = {
    "Gc",
    {Move::R2, Move::U_PRIME, Move::R, Move::U_PRIME, Move::R, Move::U,
     Move::R_PRIME, Move::U, Move::R2, Move::U, Move::D_PRIME, Move::R,
     Move::U_PRIME, Move::R_PRIME, Move::D}
};

const PLLCase GD_PERM = {
    "Gd",
    {Move::R, Move::U, Move::R_PRIME, Move::U_PRIME, Move::D, Move::R2,
     Move::U_PRIME, Move::R, Move::U_PRIME, Move::R_PRIME, Move::U, Move::R_PRIME,
     Move::U, Move::R2, Move::D_PRIME}
};

const PLLCase JA_PERM = {
    "Ja",
    {Move::R_PRIME, Move::U, Move::L_PRIME, Move::U2, Move::R, Move::U_PRIME,
     Move::R_PRIME, Move::U2, Move::R, Move::L}
};

const PLLCase JB_PERM = {
    "Jb",
    {Move::R, Move::U, Move::R_PRIME, Move::F_PRIME, Move::R, Move::U,
     Move::R_PRIME, Move::U_PRIME, Move::R_PRIME, Move::F, Move::R2,
     Move::U_PRIME, Move::R_PRIME}
};

const PLLCase NA_PERM = {
    "Na",
    {Move::R, Move::U, Move::R_PRIME, Move::U, Move::R, Move::U, Move::R_PRIME,
     Move::F_PRIME, Move::R, Move::U, Move::R_PRIME, Move::U_PRIME, Move::R_PRIME,
     Move::F, Move::R2, Move::U_PRIME, Move::R_PRIME, Move::U2, Move::R,
     Move::U_PRIME, Move::R_PRIME}
};

const PLLCase NB_PERM = {
    "Nb",
    {Move::R_PRIME, Move::U, Move::R, Move::U_PRIME, Move::R_PRIME, Move::F_PRIME,
     Move::U_PRIME, Move::F, Move::R, Move::U, Move::R_PRIME, Move::F,
     Move::R_PRIME, Move::F_PRIME, Move::R, Move::U_PRIME, Move::R}
};

const PLLCase RA_PERM = {
    "Ra",
    {Move::R, Move::U_PRIME, Move::R_PRIME, Move::U_PRIME, Move::R, Move::U,
     Move::R, Move::D, Move::R_PRIME, Move::U_PRIME, Move::R, Move::D_PRIME,
     Move::R_PRIME, Move::U2, Move::R_PRIME}
};

const PLLCase RB_PERM = {
    "Rb",
    {Move::R2, Move::F, Move::R, Move::U, Move::R, Move::U_PRIME, Move::R_PRIME,
     Move::F_PRIME, Move::R, Move::U2, Move::R_PRIME, Move::U2, Move::R}
};

const PLLCase T_PERM = {
    "T",
    {Move::R, Move::U, Move::R_PRIME, Move::U_PRIME, Move::R_PRIME, Move::F,
     Move::R2, Move::U_PRIME, Move::R_PRIME, Move::U_PRIME, Move::R, Move::U,
     Move::R_PRIME, Move::F_PRIME}
};

const PLLCase V_PERM = {
    "V",
    {Move::R_PRIME, Move::U, Move::R_PRIME, Move::U_PRIME, Move::R, Move::D_PRIME,
     Move::R_PRIME, Move::D, Move::R_PRIME, Move::U, Move::D_PRIME, Move::R2,
     Move::U_PRIME, Move::R2, Move::D, Move::R2}
};

const PLLCase Y_PERM = {
    "Y",
    {Move::F, Move::R, Move::U_PRIME, Move::R_PRIME, Move::U_PRIME, Move::R,
     Move::U, Move::R_PRIME, Move::F_PRIME, Move::R, Move::U, Move::R_PRIME,
     Move::U_PRIME, Move::R_PRIME, Move::F, Move::R, Move::F_PRIME}
};

} // namespace pll
