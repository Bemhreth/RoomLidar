// SPDX-License-Identifier: Apache-2.0
// Guesses what a scanned object is from its 3D shape and from what the camera model sees.
#pragma once
#include "places.h"

enum Label { lNone, lTable, lChair, lSofa, lBed, lCupboard, lTv, lFridge, lToilet, lPlant, lSink, lOven, lPerson, lVehicle, kLabels };
const char* labelName(int label);
int labelFromCoco(int cocoClass);  // lNone if it is of no interest here

struct Detection { int label; float score; float x0, y0, x1, y1; };  // box in camera pixels

// How well the shape alone fits each label, 0..1.
void shapeScores(const ReconMap& map, const Item& item, float out[kLabels]);
// Combines both kinds of evidence into item.label and item.sure.
void decideLabel(const float shape[kLabels], Item* item);
