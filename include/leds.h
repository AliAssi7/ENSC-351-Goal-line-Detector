#ifndef LEDS_H
#define LEDS_H

namespace leds {

// Both lights green and red together (only used for the Awaiting Decision flash).
enum class Color { Off, Green, Red, Both };

// Opens all LEDs (off). Returns false if any could not be opened;
// the others still work.
bool init();

// Lights only the given LED (or both). Returns false if a GPIO write failed.
bool show(Color color);

void cleanup();

}

#endif
