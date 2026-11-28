package main

import (
	"math"
	"math/rand"
	"testing"
)

// TestNormaliseLastIsScaleInvariant pins the reason the weight-sum rounding
// lands harmlessly in the normalise-last order: the sum appears once as a
// scalar factor common to all four components, and the final normalisation
// removes it exactly.
func TestNormaliseLastIsScaleInvariant(t *testing.T) {
	rng := rand.New(rand.NewSource(1))
	for _, n := range []int{2, 4, 8, 16} {
		qs, ws := makeInputs(rng, n, 90, 255)
		base := nlChain(qs, ws)
		// A relative error on the total weight sum, the only sum this order has.
		pert := nlChainSumPerturbed(qs, ws, 1e-3)
		if d := angleDeg(base, pert); d > 1e-9 {
			t.Fatalf("n=%d: normalise-last moved by %.3e deg under a 1e-3 sum error", n, d)
		}
	}
}

// TestRelativeRoundingDoesNotGrowWithPathCount is the empirical refutation of
// the "one amplification per interpolation" claim. With IEEE arithmetic the
// per-node error is relative; the chain's sensitivity coefficients w_k/S_n are
// convex and sum to one, so the deviation is bounded by the pose spread and
// does not increase with n.
func TestRelativeRoundingDoesNotGrowWithPathCount(t *testing.T) {
	const trials = 300
	var mean [2]float64 // n=2, n=16
	for i, n := range []int{2, 16} {
		for tr := 0; tr < trials; tr++ {
			rng := rand.New(rand.NewSource(subSeed(n, tr)))
			qs, ws := makeInputs(rng, n, 90, 255)
			ref := exactAverage(qs, ws)
			mean[i] += angleDeg(nfRatioChain(qs, ws, nil, nil), ref)
		}
		mean[i] /= trials
	}
	// Allow generous slack: the point is the absence of an order-of-magnitude
	// growth, not a tight bound.
	if mean[1] > 4*mean[0] {
		t.Fatalf("relative error grew with n: n=2 %.3e deg, n=16 %.3e deg", mean[0], mean[1])
	}
}

// TestAbsoluteErrorGrows is the counterfactual: an absolute error at each split
// ratio does accumulate with the path count. This is what a factor-of-n model
// describes, and it is not what IEEE division produces.
func TestAbsoluteErrorGrows(t *testing.T) {
	const delta = 1e-6
	var dev [2]float64
	for i, n := range []int{2, 16} {
		qs := make([]Q, n)
		ws := make([]float64, n)
		for j := 0; j < n; j++ {
			qs[j] = axisAngle(1, 0, 0, (90.0/float64(n-1)*float64(j))*math.Pi/180)
			ws[j] = 1
		}
		absd := make([]float64, n-1)
		for k := range absd {
			absd[k] = delta
		}
		dev[i] = angleDeg(nfRatioChain(qs, ws, nil, absd), nfRatioChain(qs, ws, nil, nil))
	}
	if dev[1] <= 2*dev[0] {
		t.Fatalf("absolute error did not grow: n=2 %.3e, n=16 %.3e", dev[0], dev[1])
	}
}
