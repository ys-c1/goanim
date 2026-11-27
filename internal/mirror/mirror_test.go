package mirror

import (
	"math"
	"testing"

	"goanim/internal/model"
	"goanim/internal/quat"
)

func testSkeleton() Skeleton {
	// 最小双侧链：根 + 左右各两根骨骼，膝部绕 x 轴弯曲。
	return Skeleton{
		Parent: []int{-1, 0, 1, 0, 3},
		Rest: [][3]float64{
			{0, 1, 0}, {-0.1, -0.1, 0}, {-0.02, -0.5, 0},
			{0.1, -0.1, 0}, {0.02, -0.5, 0},
		},
		BendAxis: [][3]float64{
			{}, {1, 0, 0}, {}, {1, 0, 0}, {},
		},
		OutChild: []int{-1, 2, -1, 4, -1},
		Pairs:    [][2]int{{1, 3}, {2, 4}},
	}
}

func randomPose(sk Skeleton, seed float64) model.Pose {
	p := model.NewPose(len(sk.Parent))
	for i := range p.Pos {
		p.Pos[i] = sk.Rest[i]
	}
	for i := range p.Rot {
		q := quat.Q{
			W: math.Cos(seed),
			X: math.Sin(seed) * 0.6,
			Y: math.Sin(seed*1.3) * 0.5,
			Z: math.Sin(seed*0.7) * 0.4,
		}.Normalize()
		p.Rot[i] = q
		seed += 0.37
	}
	return p
}

// 正确镜像后整链世界位姿必须严格等于原姿态的反射。
func TestCorrectMirrorWorldReflection(t *testing.T) {
	sk := testSkeleton()
	for k := 0; k < 8; k++ {
		p := randomPose(sk, 0.2+float64(k)*0.31)
		if r := ReflectionResidual(p, sk, Correct); r > 1e-12 {
			t.Fatalf("正确镜像反射残差 %v 超 1e-12", r)
		}
	}
}

// 只翻位移、旋转不变时，含 y/z 轴旋转分量的位姿必然产生非零残差（手性破坏）。
func TestNaiveMirrorBreaksChirality(t *testing.T) {
	sk := testSkeleton()
	p := model.NewPose(len(sk.Parent))
	for i := range p.Pos {
		p.Pos[i] = sk.Rest[i]
	}
	p.Rot[1] = quat.Q{W: math.Cos(0.4), Z: math.Sin(0.4)}.Normalize() // 绕 z 轴
	if r := ReflectionResidual(p, sk, Naive); r < 1e-6 {
		t.Fatalf("错误镜像残差应为非零，实际 %v", r)
	}
}

// 正确镜像：无符号夹角逐对相等，有符号夹角逐对相反。
func TestAngleInvarianceCorrectMirror(t *testing.T) {
	sk := testSkeleton()
	skM := sk.Reflected()
	for k := 0; k < 8; k++ {
		p := randomPose(sk, 0.2+float64(k)*0.31)
		before := JointAngles(p, sk)
		after := JointAngles(Mirror(p, Correct), skM)
		if len(before) != len(after) {
			t.Fatal("夹角数量不一致")
		}
		for j := range before {
			if d := math.Abs(after[j].UnsignedDeg - before[j].UnsignedDeg); d > 1e-9 {
				t.Fatalf("骨 %d 无符号夹角不守恒: %v vs %v", before[j].Bone, before[j].UnsignedDeg, after[j].UnsignedDeg)
			}
			if d := math.Abs(after[j].SignedDeg + before[j].SignedDeg); d > 1e-9 {
				t.Fatalf("骨 %d 有符号夹角未变号守恒: %v vs %v", before[j].Bone, before[j].SignedDeg, after[j].SignedDeg)
			}
		}
	}
}

// 正确镜像：左右对称点距离逐对不变。
func TestPairDistancePreserved(t *testing.T) {
	sk := testSkeleton()
	skM := sk.Reflected()
	for k := 0; k < 8; k++ {
		p := randomPose(sk, 0.2+float64(k)*0.31)
		posB, _ := FK(p, sk)
		posA, _ := FK(Mirror(p, Correct), skM)
		db, da := PairDistances(posB, sk), PairDistances(posA, skM)
		for i := range db {
			if d := math.Abs(da[i] - db[i]); d > 1e-12 {
				t.Fatalf("对称对 %d 距离改变: %v vs %v", i, db[i], da[i])
			}
		}
	}
}

// (w,x,y,z)->(w,x,-y,-z) 必须满足旋转共轭恒等式 R_q' S = S R_q。
func TestQuaternionMirrorConjugationIdentity(t *testing.T) {
	sk := testSkeleton()
	vs := [][3]float64{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}, {0.3, -0.7, 0.5}}
	for k := 0; k < 8; k++ {
		p := randomPose(sk, 0.2+float64(k)*0.31)
		mp := Mirror(p, Correct)
		for i := range p.Rot {
			for _, v := range vs {
				lhs := mp.Rot[i].Rotate(reflect(v))
				rhs := reflect(p.Rot[i].Rotate(v))
				for c := 0; c < 3; c++ {
					if math.Abs(lhs[c]-rhs[c]) > 1e-12 {
						t.Fatalf("骨 %d 共轭恒等式失效", i)
					}
				}
			}
		}
	}
}
