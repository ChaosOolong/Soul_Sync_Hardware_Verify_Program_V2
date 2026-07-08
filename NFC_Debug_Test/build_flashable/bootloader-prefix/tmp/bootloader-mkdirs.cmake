# Distributed under the OSI-approved BSD 3-Clause License.  See accompanying
# file LICENSE.rst or https://cmake.org/licensing for details.

cmake_minimum_required(VERSION ${CMAKE_VERSION}) # this file comes with cmake

# If CMAKE_DISABLE_SOURCE_CHANGES is set to true and the source directory is an
# existing directory in our source tree, calling file(MAKE_DIRECTORY) on it
# would cause a fatal error, even though it would be a no-op.
if(NOT EXISTS "D:/espidf_6.0/.espressif/v6.0/esp-idf/components/bootloader/subproject")
  file(MAKE_DIRECTORY "D:/espidf_6.0/.espressif/v6.0/esp-idf/components/bootloader/subproject")
endif()
file(MAKE_DIRECTORY
  "D:/from desktop/AAAAzhuoran/1.soulsync/NFC_test/NFC_Debug_Test/build_flashable/bootloader"
  "D:/from desktop/AAAAzhuoran/1.soulsync/NFC_test/NFC_Debug_Test/build_flashable/bootloader-prefix"
  "D:/from desktop/AAAAzhuoran/1.soulsync/NFC_test/NFC_Debug_Test/build_flashable/bootloader-prefix/tmp"
  "D:/from desktop/AAAAzhuoran/1.soulsync/NFC_test/NFC_Debug_Test/build_flashable/bootloader-prefix/src/bootloader-stamp"
  "D:/from desktop/AAAAzhuoran/1.soulsync/NFC_test/NFC_Debug_Test/build_flashable/bootloader-prefix/src"
  "D:/from desktop/AAAAzhuoran/1.soulsync/NFC_test/NFC_Debug_Test/build_flashable/bootloader-prefix/src/bootloader-stamp"
)

set(configSubDirs )
foreach(subDir IN LISTS configSubDirs)
    file(MAKE_DIRECTORY "D:/from desktop/AAAAzhuoran/1.soulsync/NFC_test/NFC_Debug_Test/build_flashable/bootloader-prefix/src/bootloader-stamp/${subDir}")
endforeach()
if(cfgdir)
  file(MAKE_DIRECTORY "D:/from desktop/AAAAzhuoran/1.soulsync/NFC_test/NFC_Debug_Test/build_flashable/bootloader-prefix/src/bootloader-stamp${cfgdir}") # cfgdir has leading slash
endif()
