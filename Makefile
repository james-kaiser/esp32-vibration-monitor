.PHONY: demo test firmware
demo:
	g++ -std=c++17 -Wall -Wextra examples/replay.cpp -o replay
	./replay

test:
	python3 -m unittest discover -s host

firmware:
	pio run
