PY ?= python3
MOD ?= 1
MODEL_DIR ?= nn/models/bidirectional_waterfall
export SYS_CC := $(abspath tools/vl_compile.sh)
export SYS_RUN := $(abspath tools/vl_run.sh)
.PHONY: link neural
link:
	mkdir -p vectors
	PY="$(PY)" MOD="$(MOD)" bash run_link.sh
neural:
	mkdir -p vectors
	PY="$(PY)" MOD="$(MOD)" BNN_IMAGE="$(MODEL_DIR)/joint_plane.kbd" DECODER_MODEL="$(MODEL_DIR)/mod$(MOD).json" bash run_link.sh

.PHONY: decoder
decoder:
	$(PY) tools/replay_neural_llr.py build/decoder
