
examples = [
    'enroll',
    'identify',
    'img-capture',
    'manage-prints',
    'verify',
    'clear-storage',
]

foreach example: examples
    executable(example,
        [ example + '.c', 'storage.c', 'utilities.c' ],
        dependencies: [
            libfprint_dep,
            glib_dep,
        ],
    )
endforeach

executable('cpp-test',
    'cpp-test.cpp',
    dependencies: libfprint_dep,
)

if 'sigfm' in driver_helpers
    executable('sigfm-eval',
        'sigfm-eval.c',
        dependencies: [
            libfprint_private_dep,
            glib_dep,
        ],
    )
endif

if installed_tests
    install_subdir('prints',
        install_dir: installed_tests_testdir)
endif
