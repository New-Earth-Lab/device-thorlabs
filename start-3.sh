#!/bin/bash
export SUB_CONTROL_URI='aeron:ipc'
export SUB_CONTROL_STREAM=1805
export PUB_STATUS_URI='aeron:ipc'
export PUB_STATUS_STREAM=1806

export JULIA_PROJECT=/opt/spiders/device-thorlabs/
export JULIA_NUM_THREADS=1
export OPENBLAS_NUM_THREADS=1

julia +1.11 -e "using ThorlabsStage; ThorlabsStage.main(ARGS)"