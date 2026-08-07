# References and Provenance

## Baseline Methods

1. K. Okumura, M. Machida, X. Defago, and Y. Tamura, "Priority Inheritance
   with Backtracking for Iterative Multi-Agent Path Finding," *Artificial
   Intelligence*, vol. 310, article 103752, 2022.

2. H. Ma, J. Li, T. K. S. Kumar, and S. Koenig, "Lifelong Multi-Agent Path
   Finding for Online Pickup and Delivery Tasks," *Proceedings of AAMAS*,
   pp. 837-845, 2017.

3. M. Liu, H. Ma, J. Li, and S. Koenig, "Task and Path Planning for
   Multi-Agent Pickup and Delivery," *Proceedings of AAMAS*, 2019.

4. Q. Xu, J. Li, S. Koenig, and H. Ma, "Multi-Goal Multi-Agent Pickup and
   Delivery," *Proceedings of IROS*, 2022.

The LNS-wPBS code in this package is an independent reproduction of reference
4 from the published algorithm description. It is not the authors' source.

## Benchmark Maps

The maps and random scenarios use the Moving AI Lab benchmark formats and
instances. The distributed files retain the original map and scenario names to
make benchmark identity explicit.

## Supplementary Derivation

`escape_reachability_derivation.tex` gives the complete local time-expanded
reachability argument used to interpret SLIM's escape mechanism. Radius,
planning horizon, and buffer-stability duration remain symbolic variables.
