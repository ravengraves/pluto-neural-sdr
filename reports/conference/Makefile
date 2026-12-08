# Requires latexmk, pdflatex and bibtex.
# Bibliography: references_annotated.bib (superset of references.bib) plus
# related_work.bib, merged by dedupe_bib.py into the generated refs_merged.bib
# because Umuroglu2017FINN appears in both and bibtex rejects repeated keys.
# The sources in ../proposal are read only and never edited.
LATEXMK ?= latexmk
# Official generic IEEE conference template (class file bundled beside this Makefile).
TEXINPUTS := $(CURDIR)/IEEE-conference-template-062824:$(TEXINPUTS):
export TEXINPUTS
BIBS = ../proposal/references_annotated.bib ../proposal/related_work.bib

.PHONY: all pdf clean

all: pdf

refs_merged.bib: $(BIBS) dedupe_bib.py
	python3 dedupe_bib.py $(BIBS) > $@

pdf: refs_merged.bib
	$(LATEXMK) -pdf -interaction=nonstopmode -halt-on-error -file-line-error paper.tex

clean:
	$(LATEXMK) -c paper.tex
