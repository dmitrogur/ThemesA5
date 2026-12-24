AUTOMAKE_OPTIONS = foreign dist-bzip2 1.6
ACLOCAL_AMFLAGS = -I m4

AM_CPPFLAGS = $(all_includes) -I$(top_srcdir)/include
SUBDIRS = include src tests

BUILT_SOURCES = $(top_srcdir)/.version
$(top_srcdir)/.version:
	echo $(VERSION) > $@-t && mv $@-t $@
dist-hook:
	echo $(VERSION) > $(distdir)/.tarball-version

EXTRA_DIST = git-version-gen .version

if HAVE_DOXYGEN

html_DATA = $(top_builddir)/build-doc/html.tar

$(html_DATA): $(top_builddir)/build-doc/html/index.html
	cd $(top_builddir)/build-doc && tar cf html.tar html

$(top_builddir)/build-doc/html/index.html: $(SOURCES) Doxyfile
	@rm -rf build-doc
	mkdir -p build-doc
	$(DOXYGEN) Doxyfile

install-data-hook:
	cd $(DESTDIR)$(htmldir) && tar xf html.tar && rm -f html.tar

uninstall-hook:
	rm -rf $(DESTDIR)$(htmldir)

DX_CLEAN = build-doc/html/search/* build-doc/{html,latex}/* build-doc/html.tar build-doc/*.tag build-doc/doxygen_sqlite3.db

endif

MOSTLYCLEANFILES = $(DX_CLEAN)
