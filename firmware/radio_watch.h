#pragma once

// Reads the loop repeats while they are switched on, each on the radios that have it. Both only read;
// neither ever makes the radio transmit. Off at every start.

#include "radio_features.h"

// Says and prints the SWR while the radio transmits, at the start and whenever it changes, for tuning an
// antenna by ear. On every radio with caps.getSwr.
FeatureStatus swrWatchQuery(bool& on);
FeatureStatus swrWatchSet(bool on);

// Prints the text the KX2 decodes (decodedTextQuery) as it comes.
FeatureStatus textWatchQuery(bool& on);
FeatureStatus textWatchSet(bool on);

// From the loop.
void pollWatchesIfDue();
