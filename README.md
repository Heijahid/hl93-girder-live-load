# HL-93 Girder Live Load / সেতুর গার্ডারে লাইভ লোড

Browser tool that moves the **AASHTO LRFD HL-93** vehicular live load across a **simple or continuous girder** using exact influence lines. It gives moment and shear envelopes, support reactions and the interior-girder **live load distribution factors**. No install, SI units.

**Live:** https://heijahid.github.io/hl93-girder-live-load/

## What it computes
- Influence lines for moment, shear and reactions of a beam with any number of spans (constant EI), from the three-moment equation.
- The worst position of each vehicle at every section, both directions of travel.
- Moment and shear envelopes for LL + IM per lane, with the governing vehicle named.
- Support reactions, including uplift at end supports of continuous beams.
- Interior girder distribution factors for moment and shear, with a warning when the girder is outside the formulas' range.

## HL-93 load model (AASHTO LRFD Article 3.6.1)
| Part | Load | Notes |
|---|---|---|
| Design truck | 35 kN + 145 kN + 145 kN | 4.3 m to the middle axle; rear spacing varies from 4.3 m to 9.0 m |
| Design tandem | 2 × 110 kN | 1.2 m apart |
| Design lane | 9.3 kN/m | Placed only where it makes the effect worse; no dynamic allowance |
| Dynamic allowance IM | 33 % | On the truck and tandem only |

The effect at each section is the larger of (truck + lane) and (tandem + lane). For negative moment, and for reactions at interior supports, the tool also checks **90 % of two trucks** (rear spacing 4.3 m, at least 15 m from the lead axle of one truck to the rear axle of the other) plus 90 % of the lane load. Axles that would reduce the effect are left off, as the specification allows.

## Theory
**Three-moment equation.** For interior support i with span Li on the left and Li+1 on the right, a unit load at distance a from the far end of a span adds a(L² − a²)/L to the right-hand side:

M(i−1)·Li + 2M(i)·(Li + Li+1) + M(i+1)·Li+1 = −Σ a(L² − a²)/L

The tool solves these equations (a tridiagonal system) for every load position. The moment at a section ξ in a span is the simple-span moment plus Ml(1 − ξ/L) + Mr·ξ/L.

**Vehicle search.** Each influence line is sampled on a 0.05 m grid, every axle position and rear spacing is tried, and the best position is refined with exact influence values, including positions with an axle directly over the section. The two-truck case is solved by keeping the best "truck behind" in a running minimum, so it takes one pass instead of trying every pair.

**Lane load.** The positive and negative parts of the influence line are integrated with 5-point Gauss–Legendre quadrature, split at the supports and the section.

**Distribution factors** (interior girder, concrete deck on steel or concrete girders; S, L, ts in mm, Kg in mm⁴):

| | One lane loaded | Two or more lanes loaded |
|---|---|---|
| Moment | 0.06 + (S/4300)^0.4 (S/L)^0.3 (Kg/(L·ts³))^0.1 | 0.075 + (S/2900)^0.6 (S/L)^0.2 (Kg/(L·ts³))^0.1 |
| Shear | 0.36 + S/7600 | 0.2 + S/3600 − (S/10700)² |

Range of applicability: 1100 ≤ S ≤ 4900 mm, 110 ≤ ts ≤ 300 mm, 6000 ≤ L ≤ 73000 mm, 4×10⁹ ≤ Kg ≤ 3×10¹² mm⁴, four or more girders. Multiple presence factors are already included in these formulas.

## Worked example (checked in `tests/test.js`)
**Simple span, L = 20 m, moment at midspan.** Influence ordinate at midspan = L/4 = 5.0. With the middle axle at midspan and 4.3 m spacings, the other two axles sit at 5.7 m and 14.3 m, where the ordinate is 10 × 5.7 / 20 = 2.85.

- Truck: 145 × 5.0 + (145 + 35) × 2.85 = **1,238 kN·m**
- Tandem: 110 × 5.0 + 110 × (10 × 8.8 / 20) = **1,034 kN·m**, so the truck governs
- Lane: 9.3 × 20² / 8 = **465 kN·m**
- LL + IM = 1.33 × 1,238 + 465 = **2,111.5 kN·m per lane**

The absolute maximum truck moment is not at midspan. The resultant of the three axles is 5.755 m behind the front axle, 1.455 m from the middle axle. Putting midspan halfway between them places the middle axle at 9.272 m, where the truck moment is **1,246.6 kN·m**.

**Shear at the support:** rear axle on the support gives 145 + 145 × 15.7/20 + 35 × 11.4/20 = **278.8 kN** from the truck; with lane load 9.3 × 20/2 = 93 kN, LL + IM = 1.33 × 278.8 + 93 = **463.8 kN per lane**.

**Two equal spans of 30 m, moment over the middle support:** the lane load over both spans gives −9.3 × 30²/8 = **−1,046.3 kN·m**. One truck gives −901.4 kN·m and two trucks −1,800.7 kN·m, so 90 % of (1.33 × −1,800.7 − 1,046.3) = **−3,097.1 kN·m per lane** governs.

**Distribution factors** for S = 2400 mm, L = 30 m, ts = 200 mm, Kg = 4×10¹¹ mm⁴, two or more lanes: moment 0.642, shear 0.816.

## Use
Open the live page, or open `index.html` in a browser. Type the spans separated by commas.

Run the tests (Node.js, no packages needed):
```
node tests/test.js
```
They check the influence lines against classical beam results (−3PL/32 and 11/16 for two spans, reactions summing to the load), the hand calculations above, the lane load over two spans, the two-truck search against a brute-force search of every pair of positions, and the distribution factor formulas.

## Limits
- Live load only. Dead load, load factors, fatigue, pedestrian load and the limit state checks are not included.
- Constant EI and simple supports. No skew correction, no exterior girder (lever rule) factors.
- The two-truck case is applied to negative moment at every section, which is conservative outside the points of contraflexure.
- L in the distribution factors is the longest span. For negative moment over a support, AASHTO uses the average of the two spans; change the spans if that matters.
- Check the edition of AASHTO LRFD and any national bridge standard your project uses. This is a learning tool.

## How this was made
I am a civil engineering student, not a programmer. This tool was built with the help of Claude, an AI assistant: the topic is bridge girder live loading, and the code and tests were written with Claude. The worked example above is checked against independent hand calculations in the tests.

## License
MIT
