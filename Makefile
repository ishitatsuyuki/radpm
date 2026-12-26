CXX := g++
CXXFLAGS := -O2 -std=c++17 -Wall -Wextra -pthread

all: libVkLayer_radpm.so radpmd

libVkLayer_radpm.so: layer.cpp radpm_ipc.h
	$(CXX) $(CXXFLAGS) -fPIC -shared layer.cpp -o $@ -lrt

radpmd: daemon.cpp radpm_ipc.h
	$(CXX) $(CXXFLAGS) daemon.cpp -o $@ -lrt

install: all
	install -Dm755 radpmd /usr/local/bin/radpmd
	install -Dm755 libVkLayer_radpm.so /usr/local/lib/libVkLayer_radpm.so
	sed 's|"./libVkLayer_radpm.so"|"/usr/local/lib/libVkLayer_radpm.so"|' VkLayer_radpm.json > /tmp/VkLayer_radpm.json
	install -Dm644 /tmp/VkLayer_radpm.json /usr/share/vulkan/implicit_layer.d/VkLayer_radpm.json
	rm -f /tmp/VkLayer_radpm.json
	install -Dm644 radpmd.service /etc/systemd/system/radpmd.service

clean:
	rm -f libVkLayer_radpm.so radpmd test_client

.PHONY: all install clean
