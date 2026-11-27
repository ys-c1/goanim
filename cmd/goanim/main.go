package main

import (
	"os"
)

func main() {
	if len(os.Args) < 2 {
		usage()
		os.Exit(2)
	}
	switch os.Args[1] {
	case "sample":
		runSample(os.Args[2:])
	case "budget":
		runBudget(os.Args[2:])
	default:
		usage()
		os.Exit(2)
	}
}

func usage() {
	os.Stderr.WriteString("usage: goanim sample --t 0.5 --bones 4\n" +
		"       goanim budget --bones 4 --bits 32 [--min 1] [--json]\n")
}
