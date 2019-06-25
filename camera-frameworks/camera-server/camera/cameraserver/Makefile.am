bin_PROGRAMS := cameraserver

cameraserver_SOURCES := main_cameraserver.cpp

cameraserver_CPPFLAGS := -std=c++14 -Wall -Wno-unused-parameter -O0 -g -rdynamic -funwind-tables
cameraserver_CPPFLAGS += -I$(top_srcdir)/camera
cameraserver_CPPFLAGS += -I$(top_srcdir)/include
cameraserver_CPPFLAGS += -I$(top_srcdir)/services

cameraserver_LDFLAGS = -llog -lcutils -lbase -lpthread -lutils
cameraserver_LDFLAGS += -L$(abs_top_builddir)/camera/.libs
cameraserver_LDFLAGS += -L$(abs_top_builddir)/services/.libs
cameraserver_LDADD := -lcameraservice -lcutils -lutils -lbinder -lcamera1_client -lbase
