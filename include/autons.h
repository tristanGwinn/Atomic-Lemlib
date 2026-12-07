#pragma once

// far side autonomous routine. begins same as common auton (reflected over y-axis), but changes after toggle flip.
void far_auto();

// this is a modified version of the regular far side autonomous routine. it scores the final pin of the original on a black goal
void modified_far_auto();

// near side (common) autonomous routine. run before skills function, 3 pins + preload = net 4
void common_auto();

// skills autonomous routine. this is a continuation of the common (near) autonomous.
void skills_auto();
