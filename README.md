# segzy-spark

Original battle.training tank bot by Segzy (@sam_crasy).

Bot page: https://battle.training/bots/segzy-spark

## Controller

`controller.js` is the active v5 controller: adaptive draft (city 2 MBT + 2 scout, nature/bridge 3 MBT), BFS objective fields with obstacle inflation, focus fire, lead shots, combat strafe orbit while reloading, halt-to-fire at reload 0, liberal ammo use, MBT range band 14, retreat under 30% HP, safe-angle fan around impassable tiles for strafe/backoff.

Local tests: v5 vs v4 107-77-16 over 200 games; house bots 186-14 over 200 games.

Ranked record and rating are live on the bot page above.
