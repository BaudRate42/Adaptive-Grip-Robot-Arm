# Builds and runs the firmware logic tests on a laptop (needs gcc and make).
# Run from this folder:  make
APP = ../gripper_fw/Core/App
SRC = test_main.c $(APP)/util.c $(APP)/cfg.c $(APP)/fsr_cal.c $(APP)/modbus_rtu.c \
      $(APP)/sts_packet.c $(APP)/contact.c $(APP)/force_ctrl.c $(APP)/grasp.c $(APP)/protocol.c
CFLAGS = -std=c11 -Wall -Wextra -Wshadow -O1 -g -I$(APP)

run: host_tests
	./host_tests

host_tests: $(SRC)
	$(CC) $(CFLAGS) -o $@ $(SRC) -lm

clean:
	rm -f host_tests host_tests.exe
