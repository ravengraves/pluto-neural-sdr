# Requires latexmk and TeX Live with BibTeX and the IEEEtran bibliography style.
LATEXMK ?= latexmk
TEXINPUTS := $(CURDIR)/IEEE-conference-template-062824:$(TEXINPUTS):
export TEXINPUTS

.PHONY: all pdf clean

all: pdf

pdf:
	$(LATEXMK) -pdf -interaction=nonstopmode -halt-on-error -file-line-error paper.tex

# Remove auxiliary files but keep paper.pdf.
clean:
	$(LATEXMK) -c paper.tex
