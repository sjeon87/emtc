set(emtc_examples
    emtc-tn-basic-example
    emtc-ntn-leo-geo-example
    emtc-coverage-comparison-example
)

foreach(example ${emtc_examples})
  build_lib_example(
    NAME ${example}
    SOURCE_FILES ${example}.cc
    LIBRARIES_TO_LINK
      ${libemtc}
      ${libcore}
      ${libnetwork}
      ${libinternet}
      ${libmobility}
      ${libapplications}
      ${libstats}
  )
endforeach()
