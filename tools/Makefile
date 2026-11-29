# Dure tools — 코드 생성과 테스트
#
#   make install   개발용 설치 (가상환경 안에서 실행)
#   make proto     protocol/*.proto → dure_tools/_gen/
#   make test      코드 생성 후 pytest

PYTHON  ?= python3
PROTO_DIR := ../protocol/node-udp
GEN_DIR   := dure_tools/_gen

.PHONY: install proto test clean

install:
	$(PYTHON) -m pip install -e '.[dev]'

proto: $(GEN_DIR)/node_pb2.py

$(GEN_DIR)/node_pb2.py: $(PROTO_DIR)/node.proto
	$(PYTHON) -m grpc_tools.protoc -I $(PROTO_DIR) --python_out=$(GEN_DIR) --pyi_out=$(GEN_DIR) node.proto

test: proto
	$(PYTHON) -m pytest -q

clean:
	rm -f $(GEN_DIR)/*_pb2.py $(GEN_DIR)/*_pb2.pyi
