#!/bin/bash
# The 18 cm flight, stopping on the top deck (x 0.4; the deck runs from -2.8 to 1.6) and standing there for the rest of the 40 s:
# run_deck.sh <policy> [rounds]. The flight-* rows keep commanding forward and walk off the deck's 0.9 m end.
D=$(cd "$(dirname "$0")" && pwd)
for n in $(seq ${2:-3}); do for v in 0.4 0.6 0.8; do "$D/run_case.sh" deck-$v-$n terrain_stairs 0.18 $v "$1" --stop-x 0.4; done; done
# The 10 cm steps the same way: past their deck (-1.8..2.6) the low-* rows go on to the arena wall at x 8.
for v in 0.4 0.6 0.8; do "$D/run_case.sh" lowdeck-$v terrain_stairs_low 0.10 $v "$1" --stop-x 0.4; done
