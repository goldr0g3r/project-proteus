# Allocation matrices, rank and conditioning (generated)

Moment row scaled by 1/L_ref, L_ref = 0.2 m, so every row is in N. Rank does not depend on this choice; singular values and condition number do.

## G1: 2 parallel, yaw only, surge free

Thrusters: port at (x,y)=(0.0, -0.2), d=(1.0, 0.0), stbd at (x,y)=(0.0, 0.2), d=(1.0, 0.0)

Full planar B (rows X [N], Y [N], N [N*m]; columns = thrusters, per newton of thrust):

```
    [+1.000, +1.000]
    [+0.000, +0.000]
    [+0.200, -0.200]
```

Controlled/constrained rows: ['N']  ->  rank 1 of 1 rows, n = 2 thrusters, redundancy n - rank = 1

Singular values (N per N): [1.4142], condition number 1.000

Null space basis (thrust patterns that produce no controlled wrench): [[0.707, 0.707]]

Note: Surge is produced but neither controlled nor constrained.

## G2: 2 parallel, yaw + zero-surge constraint

Thrusters: port at (x,y)=(0.0, -0.2), d=(1.0, 0.0), stbd at (x,y)=(0.0, 0.2), d=(1.0, 0.0)

Full planar B (rows X [N], Y [N], N [N*m]; columns = thrusters, per newton of thrust):

```
    [+1.000, +1.000]
    [+0.000, +0.000]
    [+0.200, -0.200]
```

Controlled/constrained rows: ['X', 'N']  ->  rank 2 of 2 rows, n = 2 thrusters, redundancy n - rank = 0

Singular values (N per N): [1.4142, 1.4142], condition number 1.000

Null space basis (thrust patterns that produce no controlled wrench): none

Note: Allocator holds net surge force at zero with priority over yaw.

## G3: 4 vectored, planar 3-DOF (surge, sway, yaw)

Thrusters: front_port at (x,y)=(0.2, -0.15), d=(0.707, 0.707), front_stbd at (x,y)=(0.2, 0.15), d=(0.707, -0.707), rear_port at (x,y)=(-0.2, -0.15), d=(0.707, -0.707), rear_stbd at (x,y)=(-0.2, 0.15), d=(0.707, 0.707)

Full planar B (rows X [N], Y [N], N [N*m]; columns = thrusters, per newton of thrust):

```
    [+0.707, +0.707, +0.707, +0.707]
    [+0.707, -0.707, -0.707, +0.707]
    [+0.247, -0.247, +0.247, -0.247]
```

Controlled/constrained rows: ['X', 'Y', 'N']  ->  rank 3 of 3 rows, n = 4 thrusters, redundancy n - rank = 1

Singular values (N per N): [2.4749, 1.4142, 1.4142], condition number 1.750

Null space basis (thrust patterns that produce no controlled wrench): [[-0.5, -0.5, 0.5, 0.5]]

Note: Allocator holds net surge and sway forces at zero with priority over yaw.
