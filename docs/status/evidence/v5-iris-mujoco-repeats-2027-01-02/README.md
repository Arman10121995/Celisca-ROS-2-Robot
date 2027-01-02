# PX4 Iris on MuJoCo: the four failed worlds after their repairs (V5, January 2, 2027)

Four of the 28 flights of the [first round](../v5-iris-mujoco-worlds-2027-01-02/README.md)
failed. Their causes and repairs are described there. This round flies those
four worlds again, and four mesh worlds that passed, to see whether the
repairs did any harm.

- `small_warehouse`, `small_house` and `celisca_floor_1_detailed` keep their goals.
- `simple_box` has a new goal, chosen by the same rule now that its walls are
  part of the collision scene. The old one lay outside the room.
- `celisca_floor_1`, `bigger_warehouse`, `residential_demo` and `warehouse_demo`
  are the four that passed before.

## Rules, fixed before the round

Each world is flown once, with the [four rules of the first round](../v5-iris-mujoco-worlds-2027-01-02/README.md#rules-fixed-before-the-round).

1. The repairs stay if all four earlier passes pass again.
2. A world counts as flown if its flight here passes. The failure of the first
   round stays on record beside it.
3. Every failure is traced.

## Results

Pending.
