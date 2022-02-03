#!/bin/bash

applySegmentation()
{
	filename=$1
	echo "in apply conversion for: $filename"
	purefilename=$(basename "${filename%.*}")
	if ! [[ -f $purefilename ]]; then
		echo "trying"
		../build/bin/MMMBimCaDetection \
			--inputMotion ${filename} 
        fi

}
export -f applySegmentation

targetfolder="/home/krebs/mounts/share/Vicon_Data/Vicon/OML/Bimanual_Manipulation_Dataset_Motion_Primitives/1723/BimanualSegmentation/InputData"

echo $targetfolder
find $targetfolder -name "*.xml" -type f | xargs -I% -P1 bash -c "applySegmentation \"%\" \"$subjectid\""
exit
