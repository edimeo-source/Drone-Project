#!/bin/sh
# Build one of the tuner apps: javac -> dx (dex) -> aapt2 (manifest + icon) -> pack + align -> sign v1/v2/v3 -> verify
# Usage: APP=<.../app/src/main> CLASS=<package path of MainActivity> VCODE=5 VNAME=3.2 OUT=<file.apk> sh build_apk_any.sh
set -e
cd /home/claude/apkbuild
CLASS=${CLASS:-edu/dtcc/elc275/tuner}
AAPT2=pkgs/aapt/package/bin/x64/linux/aapt2
rm -rf out /tmp/jc && mkdir -p out/res /tmp/jc
javac -Xlint:-options -source 8 -target 8 -bootclasspath pkgs/android-33.jar -d /tmp/jc $APP/java/$CLASS/MainActivity.java 2>&1 | grep -v "JAVA_TOOL\|^Note" || true
java -jar dxbuild/dx.jar --dex --min-sdk-version=24 --output=out/classes.dex /tmp/jc 2>&1 | grep -v JAVA_TOOL || true
$AAPT2 compile --dir $APP/res -o out/res/
$AAPT2 link -o out/base.apk -I pkgs/android-33.jar --manifest $APP/AndroidManifest.xml out/res/*.flat --min-sdk-version 24 --target-sdk-version 33 --version-code $VCODE --version-name $VNAME
python3 -I scripts/pack.py out/base.apk out/classes.dex out/unsigned.apk > /dev/null
node scripts/sign.mjs out/unsigned.apk out/signed.apk keys/key.pem keys/cert.pem
python3 -I -c "import sys; sys.path.insert(0,'verify'); sys.argv=['apksigtool','verify','out/signed.apk']; import apksigtool; sys.exit(apksigtool.main())" 2>&1 | grep -v PROTOTYPE
jarsigner -verify out/signed.apk 2>&1 | grep -v JAVA_TOOL | head -1
cp out/signed.apk "$OUT"
