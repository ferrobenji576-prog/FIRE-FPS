
EE_BIN = fps.elf

EE_OBJS = src/main.o

EE_LIBS = -lpad

all: $(EE_BIN)

clean:
	rm -f $(EE_OBJS) $(EE_BIN)

include $(PS2SDK)/samples/Makefile.pref
include $(PS2SDK)/samples/Makefile.eeglobal
