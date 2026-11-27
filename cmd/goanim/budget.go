package main

import (
	"bytes"
	"encoding/json"
	"flag"
	"fmt"
	"os"
	"text/tabwriter"

	"goanim/api"
)

func newFlagSet(name string) *flag.FlagSet {
	return flag.NewFlagSet(name, flag.ContinueOnError)
}

type planJSON struct {
	ErrorLaw string     `json:"error_law"`
	Case     caseReport `json:"case"`
}

type caseReport struct {
	Bones          int        `json:"bones"`
	Budget         int        `json:"budget_bits"`
	MinBits        int        `json:"min_bits"`
	Optimal        planReport `json:"optimal"`
	Equal          planReport `json:"equal"`
	ImproveSS      float64    `json:"improve_sum_sq_ratio"`
	ImproveTotal   float64    `json:"improve_total_ratio"`
	WaterfillRatio float64    `json:"waterfill_theory_ratio"`
}

type planReport struct {
	Name     string        `json:"name"`
	Joints   []jointReport `json:"joints"`
	SumSq    float64       `json:"sum_sq_deg2"`
	TotalErr float64       `json:"total_err_deg"`
}

type jointReport struct {
	Name   string  `json:"name"`
	Amp    float64 `json:"amp"`
	Bits   int     `json:"bits"`
	ErrDeg float64 `json:"err_deg"`
	CostSq float64 `json:"cost_deg2"`
	Exact  float64 `json:"bits_waterfill"`
}

func toPlan(p api.BudgetPlan, exact []float64) planReport {
	r := planReport{Name: p.Name, SumSq: p.Cost, TotalErr: p.Total}
	for i, j := range p.Joints {
		e := 0.0
		if i < len(exact) {
			e = exact[i]
		}
		r.Joints = append(r.Joints, jointReport{
			Name: j.Name, Amp: j.Amp, Bits: j.Bits, ErrDeg: j.Err,
			CostSq: j.Cost, Exact: e,
		})
	}
	return r
}

func runBudget(args []string) {
	fs := newFlagSet("budget")
	bones := fs.Int("bones", 4, "关节档位 4 或 8")
	bits := fs.Int("bits", 32, "总位数预算")
	min := fs.Int("min", 1, "每关节最少位数")
	asJSON := fs.Bool("json", false, "输出 JSON")
	if err := fs.Parse(args); err != nil {
		os.Exit(2)
	}
	profile, err := api.StandardProfile(*bones)
	if err != nil {
		fmt.Fprintln(os.Stderr, "budget failed:", err)
		os.Exit(1)
	}
	opt, eq, err := api.AllocateBudget(profile, api.BudgetOptions{Budget: *bits, MinBits: *min})
	if err != nil {
		fmt.Fprintln(os.Stderr, "budget failed:", err)
		os.Exit(1)
	}
	exact, err := api.WaterfillBits(profile, *bits)
	if err != nil {
		fmt.Fprintln(os.Stderr, "budget failed:", err)
		os.Exit(1)
	}
	ratio, err := api.WaterfillRatio(profile)
	if err != nil {
		fmt.Fprintln(os.Stderr, "budget failed:", err)
		os.Exit(1)
	}
	cr := caseReport{
		Bones: *bones, Budget: *bits, MinBits: *min,
		Optimal:        toPlan(opt, exact),
		Equal:          toPlan(eq, nil),
		ImproveSS:      opt.Cost / eq.Cost,
		ImproveTotal:   opt.Total / eq.Total,
		WaterfillRatio: ratio,
	}
	if *asJSON {
		enc := json.NewEncoder(os.Stdout)
		enc.SetIndent("", "  ")
		if err := enc.Encode(planJSON{ErrorLaw: "e_i = A_i/2^{b_i}; E = sqrt(sum e_i^2)", Case: cr}); err != nil {
			os.Exit(1)
		}
		return
	}
	var b bytes.Buffer
	w := tabwriter.NewWriter(&b, 2, 4, 2, ' ', 0)
	fmt.Fprintf(w, "n=%d  B=%d  minBits=%d\n", *bones, *bits, *min)
	fmt.Fprintln(w, "关节\t半量程\t注水b*\tOpt位\tOpt误差\tOpt代价\t均位\t均误差\t均代价")
	for i := range profile {
		fmt.Fprintf(w, "%s\t%.0f\t%.3f\t%d\t%.6g\t%.6g\t%d\t%.6g\t%.6g\n",
			profile[i].Name, profile[i].Amp, exact[i],
			opt.Joints[i].Bits, opt.Joints[i].Err, opt.Joints[i].Cost,
			eq.Joints[i].Bits, eq.Joints[i].Err, eq.Joints[i].Cost)
	}
	fmt.Fprintf(w, "合计\t-\t%.2f\t%d\t-\t%.6g\t%d\t-\t%.6g\n",
		sumList(exact), sumBits(opt), opt.Cost, sumBits(eq), eq.Cost)
	w.Flush()
	fmt.Fprint(os.Stdout, b.String())
	fmt.Fprintf(os.Stdout, "平方和比 %.4f，总误差比 %.4f（降 %.2f%%），连续注水 G^2/R^2=%.4f\n",
		cr.ImproveSS, cr.ImproveTotal, 100*(1-cr.ImproveTotal), ratio)
}

func sumList(x []float64) float64 {
	s := 0.0
	for _, v := range x {
		s += v
	}
	return s
}

func sumBits(p api.BudgetPlan) int {
	s := 0
	for _, j := range p.Joints {
		s += j.Bits
	}
	return s
}
