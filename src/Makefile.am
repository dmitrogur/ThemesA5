SUBDIRS = codec l1 sdr

AM_CPPFLAGS = $(all_includes) -I$(top_srcdir)/include -I$(top_builddir)
AM_CFLAGS = -Wall $(LIBOSMOCORE_CFLAGS) $(LIBOSMODSP_CFLAGS)

bin_PROGRAMS = gmr1_rx gmr1_rach_gen gmr1_gen_mat gmr1_ambe_decode

gmr1_rx_SOURCES = gmr1_rx.c gsmtap.c gmr1_ks_collect.c
gmr1_rx_LDADD = $(top_builddir)/src/l1/libgmr1-l1.a \
		$(top_builddir)/src/sdr/libgmr1-sdr.a \
		$(LIBOSMOCORE_LIBS) $(LIBOSMODSP_LIBS) $(FFTW3F_LIBS)

gmr1_rach_gen_SOURCES = gmr1_rach_gen.c
gmr1_rach_gen_LDADD = $(top_builddir)/src/l1/libgmr1-l1.a \
		      $(top_builddir)/src/sdr/libgmr1-sdr.a \
		      $(LIBOSMOCORE_LIBS) $(LIBOSMODSP_LIBS) $(FFTW3F_LIBS)

gmr1_gen_mat_SOURCES = gmr1_gen_mat.c
gmr1_gen_mat_LDADD = $(top_builddir)/src/l1/libgmr1-l1.a \
		     $(LIBOSMOCORE_LIBS)

gmr1_ambe_decode_SOURCES = gmr1_ambe_decode.c
gmr1_ambe_decode_LDADD = $(top_builddir)/src/codec/libgmr1-codec.a \
			 $(LIBOSMOCORE_LIBS) -lm

noinst_LIBRARIES = liba5obs.a
liba5obs_a_SOURCES = a5_obs.c

bin_PROGRAMS += gmr1_ks_extract

gmr1_ks_extract_SOURCES = gmr1_ks_extract.c gmr1_known_voice.c
gmr1_ks_extract_LDADD   = $(LIBOSMOCORE_LIBS)

# R20 native metadata and multi-follow belong to the core receiver.
EXTRA_DIST = gmr1_r20_monitor.h gmr1_r20_multifollow.h gmr1_r20_rc8_voice.h gmr1_r7_si.h
