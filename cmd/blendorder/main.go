// Command blendorder tests the claim that normalising blend weights before each
// interpolation amplifies the rounding of the weight sum by a factor of the
// number of blend paths, while normalising once at the end does not.
//
// The quantity under test is the weighted mean of n unit quaternions with
// positive weights w_i:
//
//	M = sum(w_i q_i) / sum(w_i)
//
// Three implementations, all equal to M over the reals:
//
//	NF-ratio  acc <- (1-t)*acc + t*q_i,   t = w_i / (S_{i-1} + w_i)
//	          the sequential fold of internal/blend.Mix; n-1 divisions of a
//	          split ratio, each computed from a local weight sum.
//	NF-accum  m <- (S_{i-1}*m + w_i*q_i) / S_i
//	          a running normalised mean; n-1 divisions of an accumulated value,
//	          so an error made early is explicitly carried into every later step.
//	NL        A <- sum w_i*q_i;  A / S_n;  normalise
//	          one division at the end. The only weight sum is S_n, it is common
//	          to all four components, and the final normalisation cancels it.
//
// Differentiating the chain settles the argument. For a relative error e_k on
// the split ratio at step k,
//
//	d(acc)/de_k = t_k * (q_k - acc_{k-1}) * S_k/S_n
//	            = (w_k/S_n) * (q_k - acc_{k-1}),
//
// so the coefficient w_k/S_n sums to one over k. For an absolute error d_k,
//
//	d(acc)/dd_k = (q_k - acc_{k-1}) * S_k/S_n,
//
// whose coefficient S_k/S_n sums to about n/2 in the worst case. So a relative
// per-node error is indeed re-counted at every node, but each count is weighted
// by a convex coefficient, and the count is normalised away. Only an absolute
// per-node error accumulates with the path count, and IEEE division produces
// relative error, not absolute.
//
// Every measured deviation is against an exact 400-bit big.Float evaluation of
// M from the same float inputs, so only arithmetic error is reported.
package main

import (
	"fmt"
	"math"
	"math/big"
	"math/rand"
)

const prec = 400

// --------------------------------------------------------------- float64 pose

type Q struct{ W, X, Y, Z float64 }

func (q Q) add(o Q) Q         { return Q{q.W + o.W, q.X + o.X, q.Y + o.Y, q.Z + o.Z} }
func (q Q) sub(o Q) Q         { return Q{q.W - o.W, q.X - o.X, q.Y - o.Y, q.Z - o.Z} }
func (q Q) dot(o Q) float64   { return q.W*q.W + q.X*q.X + q.Y*q.Y + q.Z*q.Z }
func (q Q) scale(s float64) Q { return Q{q.W * s, q.X * s, q.Y * s, q.Z * s} }

func (q Q) norm() Q {
	n := math.Sqrt(q.dot(q))
	if n == 0 {
		return Q{1, 0, 0, 0}
	}
	return q.scale(1 / n)
}

func angleDeg(a, b Q) float64 {
	d, s := a.sub(b), a.add(b)
	return 2 * math.Atan2(math.Sqrt(d.dot(d)), math.Sqrt(s.dot(s))) * 180 / math.Pi
}

// --------------------------------------------------------------- float32 pose

type Q32 struct{ W, X, Y, Z float32 }

func (q Q32) add(o Q32) Q32       { return Q32{q.W + o.W, q.X + o.X, q.Y + o.Y, q.Z + o.Z} }
func (q Q32) scale(s float32) Q32 { return Q32{q.W * s, q.X * s, q.Y * s, q.Z * s} }
func (q Q32) f64() Q {
	return Q{W: float64(q.W), X: float64(q.X), Y: float64(q.Y), Z: float64(q.Z)}
}

func (q Q32) norm() Q32 {
	n := float32(math.Sqrt(float64(q.W*q.W + q.X*q.X + q.Y*q.Y + q.Z*q.Z)))
	if n == 0 {
		return Q32{1, 0, 0, 0}
	}
	return Q32{q.W / n, q.X / n, q.Y / n, q.Z / n}
}

// --------------------------------------------------------------- exact reference

func exactAverage(qs []Q, ws []float64) Q {
	F := func(x float64) *big.Float { return new(big.Float).SetPrec(prec).SetFloat64(x) }
	acc := [4]*big.Float{}
	for k := range acc {
		acc[k] = new(big.Float).SetPrec(prec)
	}
	for i := range qs {
		v := [4]float64{qs[i].W, qs[i].X, qs[i].Y, qs[i].Z}
		for k := 0; k < 4; k++ {
			acc[k].Add(acc[k], new(big.Float).SetPrec(prec).Mul(F(ws[i]), F(v[k])))
		}
	}
	ss := new(big.Float).SetPrec(prec)
	for k := 0; k < 4; k++ {
		ss.Add(ss, new(big.Float).SetPrec(prec).Mul(acc[k], acc[k]))
	}
	nrm := new(big.Float).SetPrec(prec).Sqrt(ss)
	out := [4]float64{}
	for k := 0; k < 4; k++ {
		v, _ := new(big.Float).SetPrec(prec).Quo(acc[k], nrm).Float64()
		out[k] = v
	}
	return Q{out[0], out[1], out[2], out[3]}
}

// --------------------------------------------------------------- tree shape

type span struct{ lo, hi int }

func (s span) leaf() bool { return s.hi-s.lo == 1 }

func halves(s span) (span, span) {
	mid := (s.lo + s.hi) / 2
	return span{s.lo, mid}, span{mid, s.hi}
}

func treeDepth(lo, hi int) int {
	if hi-lo == 1 {
		return 0
	}
	mid := (lo + hi) / 2
	l, r := treeDepth(lo, mid), treeDepth(mid, hi)
	if l > r {
		return l + 1
	}
	return r + 1
}

func sumF64(ws []float64, lo, hi int) float64 {
	s := 0.0
	for i := lo; i < hi; i++ {
		s += ws[i]
	}
	return s
}

func sumF32(ws []float32, lo, hi int) float32 {
	s := float32(0)
	for i := lo; i < hi; i++ {
		s += ws[i]
	}
	return s
}

// --------------------------------------------------------------- f64 blends

// nfRatioTree is the balanced-tree version of normalise-first: the split ratio
// comes from each node's own weight sums, and no intermediate pose is
// renormalised. Over the reals it equals the chain, so a measured difference is
// arithmetic only.
func nfRatioTree(qs []Q, ws []float64, s span) Q {
	if s.leaf() {
		return qs[s.lo]
	}
	l, r := halves(s)
	t := sumF64(ws, r.lo, r.hi) / (sumF64(ws, l.lo, l.hi) + sumF64(ws, r.lo, r.hi))
	a, b := nfRatioTree(qs, ws, l), nfRatioTree(qs, ws, r)
	return a.scale(1 - t).add(b.scale(t))
}

func nlTree(qs []Q, ws []float64, s span) Q {
	if s.leaf() {
		return qs[s.lo].scale(ws[s.lo])
	}
	l, r := halves(s)
	return nlTree(qs, ws, l).add(nlTree(qs, ws, r))
}

func nlFinish(q Q, ws []float64) Q { return q.scale(1 / sumF64(ws, 0, len(ws))).norm() }

// nfRatioChain is the sequential fold of internal/blend.Mix. rel scales every
// split ratio by 1+rel[i]; abs adds abs[i]. Pass nil for neither.
func nfRatioChain(qs []Q, ws []float64, rel, abs []float64) Q {
	acc := qs[0]
	used := ws[0]
	for i := 1; i < len(qs); i++ {
		t := ws[i] / (used + ws[i])
		if rel != nil {
			t *= 1 + rel[i-1]
		}
		if abs != nil {
			t += abs[i-1]
		}
		acc = acc.scale(1 - t).add(qs[i].scale(t))
		used += ws[i]
	}
	return acc.norm()
}

func nfAccumChain(qs []Q, ws []float64) Q {
	m := qs[0]
	S := ws[0]
	for i := 1; i < len(qs); i++ {
		m = m.scale(S).add(qs[i].scale(ws[i])).scale(1 / (S + ws[i]))
		S += ws[i]
	}
	return m.norm()
}

func nlChain(qs []Q, ws []float64) Q {
	var acc Q
	for i := range qs {
		acc = acc.add(qs[i].scale(ws[i]))
	}
	return nlFinish(acc, ws)
}

// nlChainSumPerturbed places a relative error of delta on the single weight
// sum S_n: the only place where normalise-last can see one.
func nlChainSumPerturbed(qs []Q, ws []float64, delta float64) Q {
	var acc Q
	for i := range qs {
		acc = acc.add(qs[i].scale(ws[i]))
	}
	S := sumF64(ws, 0, len(ws))
	return acc.scale(1 / (S * (1 + delta))).norm()
}

// --------------------------------------------------------------- f32 blends

func nfRatioChain32(qs []Q32, ws []float32) Q32 {
	acc := qs[0]
	used := ws[0]
	for i := 1; i < len(qs); i++ {
		t := ws[i] / (used + ws[i])
		acc = acc.scale(1 - t).add(qs[i].scale(t))
		used += ws[i]
	}
	return acc.norm()
}

func nfAccumChain32(qs []Q32, ws []float32) Q32 {
	m := qs[0]
	S := ws[0]
	for i := 1; i < len(qs); i++ {
		m = m.scale(S).add(qs[i].scale(ws[i])).scale(1 / (S + ws[i]))
		S += ws[i]
	}
	return m.norm()
}

func nlChain32(qs []Q32, ws []float32) Q32 {
	var acc Q32
	for i := range qs {
		acc = acc.add(qs[i].scale(ws[i]))
	}
	return acc.scale(1 / sumF32(ws, 0, len(ws))).norm()
}

// --------------------------------------------------------------- helpers

func axisAngle(ax, ay, az, ang float64) Q {
	n := math.Sqrt(ax*ax + ay*ay + az*az)
	s := math.Sin(ang / 2)
	return Q{W: math.Cos(ang / 2), X: ax / n * s, Y: ay / n * s, Z: az / n * s}
}

func makeInputs(rng *rand.Rand, n int, spreadDeg, quantLevels float64) ([]Q, []float64) {
	qs := make([]Q, n)
	ws := make([]float64, n)
	for i := 0; i < n; i++ {
		qs[i] = axisAngle(rng.NormFloat64(), rng.NormFloat64(), rng.NormFloat64(),
			spreadDeg*math.Pi/180*(0.4+0.6*rng.Float64()))
		ws[i] = math.Round((0.05+rng.Float64())*quantLevels) / quantLevels
	}
	return qs, ws
}

func subSeed(n, tr int) int64 { return int64(n)*100000 + int64(tr) }

func fitSlope(ns, devs []float64) float64 {
	var mx, my float64
	for i := range ns {
		mx += math.Log(ns[i])
		my += math.Log(devs[i])
	}
	mx /= float64(len(ns))
	my /= float64(len(ns))
	var num, den float64
	for i := range ns {
		dx := math.Log(ns[i]) - mx
		num += dx * (math.Log(devs[i]) - my)
		den += dx * dx
	}
	return num / den
}

func main() {
	const trials = 3000
	const spread = 90.0
	headline := []int{2, 4, 8, 16}
	wide := []int{2, 4, 8, 16, 32, 64, 128}

	// ---------------- 1: headline, IEEE f64, degrees ----------------
	fmt.Println("1. Pure IEEE-754 rounding in float64, chain topology.")
	fmt.Println("   Deviation from the exact weighted mean of the same 8-bit-rounded weights,")
	fmt.Println("   degrees. n paths, n-1 interpolations. A factor-of-n law would give slope ~1.")
	fmt.Printf("%-4s %-5s | %-12s %-12s %-12s | %-12s %-12s %-12s\n",
		"n", "intp", "NF-ratio max", "NF-accum max", "NL max", "NF-ratio mean", "NF-accum mean", "NL mean")
	for _, n := range headline {
		var aM, bM, cM, aS, bS, cS float64
		for tr := 0; tr < trials; tr++ {
			rng := rand.New(rand.NewSource(subSeed(n, tr)))
			qs, ws := makeInputs(rng, n, spread, 255)
			ref := exactAverage(qs, ws)
			e1 := angleDeg(nfRatioChain(qs, ws, nil, nil), ref)
			e2 := angleDeg(nfAccumChain(qs, ws), ref)
			e3 := angleDeg(nlChain(qs, ws), ref)
			aM, bM, cM = math.Max(aM, e1), math.Max(bM, e2), math.Max(cM, e3)
			aS, bS, cS = aS+e1, bS+e2, cS+e3
		}
		fmt.Printf("%-4d %-5d | %-12.3e %-12.3e %-12.3e | %-12.3e %-12.3e %-12.3e\n",
			n, n-1, aM, bM, cM, aS/trials, bS/trials, cS/trials)
	}

	// ---------------- 2: extrapolation and slopes ----------------
	fmt.Println()
	fmt.Println("2. Extrapolation to n=128, mean deviation, and the log-log slope.")
	fmt.Printf("%-4s %-5s | %-13s %-13s %-13s\n", "n", "intp", "NF-ratio f64", "NF-accum f64", "NL f64")
	var xn, yR, yA, yN []float64
	for _, n := range wide {
		var aS, bS, cS float64
		for tr := 0; tr < trials; tr++ {
			rng := rand.New(rand.NewSource(subSeed(n, tr)))
			qs, ws := makeInputs(rng, n, spread, 255)
			ref := exactAverage(qs, ws)
			aS += angleDeg(nfRatioChain(qs, ws, nil, nil), ref)
			bS += angleDeg(nfAccumChain(qs, ws), ref)
			cS += angleDeg(nlChain(qs, ws), ref)
		}
		xn = append(xn, float64(n))
		yR = append(yR, aS/trials)
		yA = append(yA, bS/trials)
		yN = append(yN, cS/trials)
		fmt.Printf("%-4d %-5d | %-13.3e %-13.3e %-13.3e\n", n, n-1, aS/trials, bS/trials, cS/trials)
	}
	fmt.Printf("   slope n=2..128: NF-ratio %+.3f  NF-accum %+.3f  NL %+.3f\n",
		fitSlope(xn, yR), fitSlope(xn, yA), fitSlope(xn, yN))

	fmt.Println()
	fmt.Println("   float32, where weight-sum rounding (~6e-8 relative) is visible:")
	fmt.Printf("%-4s %-5s | %-13s %-13s %-13s\n", "n", "intp", "NF-ratio f32", "NF-accum f32", "NL f32")
	var x32, zR, zA, zN []float64
	for _, n := range wide {
		var aS, bS, cS float64
		for tr := 0; tr < trials; tr++ {
			rng := rand.New(rand.NewSource(subSeed(n, tr)))
			qs, ws := makeInputs(rng, n, spread, 255)
			qs32 := make([]Q32, n)
			ws32 := make([]float32, n)
			wsExact := make([]float64, n)
			for i := range qs {
				qs32[i] = Q32{float32(qs[i].W), float32(qs[i].X), float32(qs[i].Y), float32(qs[i].Z)}
				ws32[i] = float32(ws[i])
				wsExact[i] = float64(ws32[i])
			}
			ref := exactAverage(qs, wsExact)
			aS += angleDeg(nfRatioChain32(qs32, ws32).f64(), ref)
			bS += angleDeg(nfAccumChain32(qs32, ws32).f64(), ref)
			cS += angleDeg(nlChain32(qs32, ws32).f64(), ref)
		}
		x32 = append(x32, float64(n))
		zR = append(zR, aS/trials)
		zA = append(zA, bS/trials)
		zN = append(zN, cS/trials)
		fmt.Printf("%-4d %-5d | %-13.3e %-13.3e %-13.3e\n", n, n-1, aS/trials, bS/trials, cS/trials)
	}
	fmt.Printf("   slope n=2..128: NF-ratio %+.3f  NF-accum %+.3f  NL %+.3f\n",
		fitSlope(x32, zR), fitSlope(x32, zA), fitSlope(x32, zN))

	// ---------------- 3: sensitivity coefficients ----------------
	fmt.Println()
	fmt.Println("3. Sensitivity to a unit error at exactly one step k, worst case over k and")
	fmt.Println("   inputs, divided by the pose spread in radians. Closed forms:")
	fmt.Println("   For one step k: relative coefficient w_k/S_n (max 1/n at k=n, sum over k = 1);")
	fmt.Println("   absolute coefficient S_k/S_n (max ~1 at k=n-1). All steps coherent: sum ~n/2.")
	fmt.Printf("%-4s %-5s | %-16s %-10s | %-16s %-10s\n",
		"n", "intp", "relative meas", "pred <=1", "absolute meas", "pred <=1")
	for _, n := range wide {
		var relMax, absMax float64
		for tr := 0; tr < 300; tr++ {
			rng := rand.New(rand.NewSource(subSeed(n, tr)))
			qs, ws := makeInputs(rng, n, spread, 255)
			ref := nfRatioChain(qs, ws, nil, nil)
			for k := 1; k < n; k++ {
				rel := make([]float64, n-1)
				rel[k-1] = 1e-6
				if d := angleDeg(nfRatioChain(qs, ws, rel, nil), ref); d > relMax {
					relMax = d
				}
				absd := make([]float64, n-1)
				absd[k-1] = 1e-9
				if d := angleDeg(nfRatioChain(qs, ws, nil, absd), ref); d > absMax {
					absMax = d
				}
			}
		}
		fmt.Printf("%-4d %-5d | %-16.3e %-10.1f | %-16.3e %-10.1f\n",
			n, n-1, relMax/1e-6/spread, 1.0, absMax/1e-9/spread, 1.0)
	}

	// ---------------- 4: where the weight sum lands ----------------
	fmt.Println()
	fmt.Println("4. Where a 1e-6 relative error on the weight sum lands, degrees.")
	fmt.Println("   NL: on S_n, the only sum, once. NF: on each local sum, n-1 times.")
	fmt.Printf("%-4s %-5s | %-24s %-24s\n", "n", "intp", "NL, delta on S_n", "NF, delta on every local sum")
	for _, n := range headline {
		var nlMax, nfMax float64
		for tr := 0; tr < 500; tr++ {
			rng := rand.New(rand.NewSource(subSeed(n, tr)))
			qs, ws := makeInputs(rng, n, spread, 255)
			ref := nlChain(qs, ws)
			if d := angleDeg(nlChainSumPerturbed(qs, ws, 1e-6), ref); d > nlMax {
				nlMax = d
			}
			rel := make([]float64, n-1)
			for i := range rel {
				rel[i] = 1e-6
			}
			ref2 := nfRatioChain(qs, ws, nil, nil)
			if d := angleDeg(nfRatioChain(qs, ws, rel, nil), ref2); d > nfMax {
				nfMax = d
			}
		}
		fmt.Printf("%-4d %-5d | %-24.3e %-24.3e\n", n, n-1, nlMax, nfMax)
	}

	// ---------------- 5: counterfactual absolute error ----------------
	fmt.Println()
	fmt.Println("5. Counterfactual: an ABSOLUTE error of 1e-6 on every split ratio, coherent sign,")
	fmt.Println("   poses along one axis spanning 90 deg. This is the only model that grows with n;")
	fmt.Println("   IEEE division rounds relatively, so it is not what the engine actually does.")
	fmt.Printf("%-4s %-5s | %-16s %-16s %-12s\n", "n", "intp", "measured deg", "coeff * 1e-6", "slope")
	var en, ea []float64
	for _, n := range []int{2, 4, 8, 16, 32, 64, 128} {
		qs := make([]Q, n)
		ws := make([]float64, n)
		for i := 0; i < n; i++ {
			qs[i] = axisAngle(1, 0, 0, (90.0/float64(n-1)*float64(i))*math.Pi/180)
			ws[i] = 1
		}
		absd := make([]float64, n-1)
		for i := range absd {
			absd[i] = 1e-6
		}
		m := angleDeg(nfRatioChain(qs, ws, nil, absd), nfRatioChain(qs, ws, nil, nil))
		coef := m / (1e-6 * 180 / math.Pi)
		en = append(en, float64(n))
		ea = append(ea, m)
		fmt.Printf("%-4d %-5d | %-16.3e %-16.3f %-12s\n", n, n-1, m, coef, "")
	}
	fmt.Printf("   log-log slope: %+.3f (grows with n, unlike relative rounding)\n", fitSlope(en, ea))

	// ---------------- 6: effects that are not rounding ----------------
	fmt.Println()
	fmt.Println("6. Effects that are NOT rounding and ARE order-sensitive (exact weights, f64, degrees).")
	fmt.Println("   renorm: normalise the intermediate pose at every node vs once at the end.")
	fmt.Println("   slerp : sequential slerp fold vs the linear weighted mean.")
	fmt.Printf("%-4s %-5s | %-26s %-26s\n", "n", "intp", "renorm-each-node vs once", "slerp-chain vs linear-mean")
	for _, n := range []int{2, 4, 8, 16} {
		var mxA, mxB float64
		for tr := 0; tr < 400; tr++ {
			rng := rand.New(rand.NewSource(subSeed(n, tr)))
			qs, ws := makeInputs(rng, n, spread, 255)
			acc := qs[0]
			used := ws[0]
			for i := 1; i < n; i++ {
				t := ws[i] / (used + ws[i])
				acc = acc.scale(1 - t).add(qs[i].scale(t)).norm()
				used += ws[i]
			}
			if d := angleDeg(acc, nlChain(qs, ws)); d > mxA {
				mxA = d
			}
			s := 0.0
			for _, w := range ws {
				s += w
			}
			p := make([]float64, n)
			for i := range ws {
				p[i] = ws[i] / s
			}
			c := qs[0]
			used = p[0]
			for i := 1; i < n; i++ {
				t := p[i] / (used + p[i])
				c = slerp(c, qs[i], t)
				used += p[i]
			}
			if d := angleDeg(c, nlChain(qs, ws)); d > mxB {
				mxB = d
			}
		}
		fmt.Printf("%-4d %-5d | %-26.3e %-26.3e\n", n, n-1, mxA, mxB)
	}

	// ---------------- 7: topology ----------------
	fmt.Println()
	fmt.Println("7. Balanced tree vs chain: same n, same n-1 interpolations, different depth.")
	fmt.Println("   Pure IEEE rounding, f64, mean degrees.")
	fmt.Printf("%-4s %-5s %-6s | %-14s %-14s %-14s\n",
		"n", "intp", "depth", "chain NF mean", "tree NF mean", "NL mean")
	for _, n := range wide {
		var chain, tree, nl float64
		reps := 500
		for tr := 0; tr < reps; tr++ {
			rng := rand.New(rand.NewSource(subSeed(n, tr)))
			qs, ws := makeInputs(rng, n, spread, 255)
			ref := exactAverage(qs, ws)
			chain += angleDeg(nfRatioChain(qs, ws, nil, nil), ref)
			tree += angleDeg(nfRatioTree(qs, ws, span{0, n}).norm(), ref)
			nl += angleDeg(nlChain(qs, ws), ref)
		}
		fmt.Printf("%-4d %-5d %-6d | %-14.3e %-14.3e %-14.3e\n",
			n, n-1, treeDepth(0, n), chain/float64(reps), tree/float64(reps), nl/float64(reps))
	}
}

// slerp is a local copy of the short-arc interpolation used by internal/quat.
func slerp(a, b Q, t float64) Q {
	if t <= 0 {
		return a
	}
	if t >= 1 {
		return b
	}
	d := a.W*b.W + a.X*b.X + a.Y*b.Y + a.Z*b.Z
	if d < 0 {
		b = Q{-b.W, -b.X, -b.Y, -b.Z}
		d = -d
	}
	if d > 0.9995 {
		return Q{
			a.W + (b.W-a.W)*t, a.X + (b.X-a.X)*t,
			a.Y + (b.Y-a.Y)*t, a.Z + (b.Z-a.Z)*t,
		}.norm()
	}
	th := math.Acos(d)
	si := math.Sin(th)
	return Q{
		(a.W*math.Sin((1-t)*th) + b.W*math.Sin(t*th)) / si,
		(a.X*math.Sin((1-t)*th) + b.X*math.Sin(t*th)) / si,
		(a.Y*math.Sin((1-t)*th) + b.Y*math.Sin(t*th)) / si,
		(a.Z*math.Sin((1-t)*th) + b.Z*math.Sin(t*th)) / si,
	}.norm()
}
