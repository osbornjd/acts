#!/usr/bin/env python3

import argparse
import os
from pathlib import Path
import glob
import acts

from acts import (
    Surface,
    MaterialMapper,
    IntersectionMaterialAssigner,
    BinnedSurfaceMaterialAccumulator,
    logging,
    GeometryContext,
)

from acts.json import MaterialMapJsonConverter

from acts.examples import (
    Sequencer,
    WhiteBoard,
    MaterialMapping,
)

from acts.examples.root import (
    RootMaterialTrackReader,
    RootMaterialTrackWriter,
    RootMaterialWriter,
)

from acts.examples.json import (
    JsonMaterialWriter,
    JsonFormat,
)

from acts.examples.odd import getOpenDataDetector, getOpenDataDetectorDirectory


def runMaterialMapping(
    surfaces: list[Surface],
    inputFile: Path,
    outputFileBase: str,
    outputMapFormats: list[str] = ["json", "root"],
    loglevel: acts.logging.Level = acts.logging.INFO,
    outputMaterialTracks: str = "material_tracks",
    treeName: str = "material_tracks",
    inputDir: str = None,
):
    # Create a sequencer
    print("Creating the sequencer with 1 thread (inter event information needed)")

    s = Sequencer(numThreads=1)

    # IO for material tracks reading
    wb = WhiteBoard(acts.logging.INFO)

    # either all track files matching the pattern in inputDir, or the single inputFile
    materialTrackFiles = [str(inputFile)]
    if inputDir is not None:
      materialTrackFiles = sorted(
        #glob.glob(os.path.join(inputDir, "geant4_material_trackssmall.root"))
        #glob.glob(os.path.join(inputDir, "geant4_material_tracks_10Mgeantinos.root"))
        # ROOT splits the output at 100 GB into <name>.root, <name>_1.root, ...;
        # [0-9] keeps the numbered pieces and excludes e.g. the TPCSurvey files
        glob.glob(os.path.join(inputDir, "geant4_material_tracks_100M_*TPCSurvey*.root"))
        #glob.glob(os.path.join(inputDir, "geant4_material_tracks_100M.root"))
        #+ glob.glob(os.path.join(inputDir, "geant4_material_tracks_100M_[0-9]*.root"))
      )

    if not materialTrackFiles:
        raise RuntimeError("No input material track files found")
    print("Reading material tracks from:", *materialTrackFiles, sep="\n  ")

    # Read material step information from a ROOT TTRee
    s.addReader(
        RootMaterialTrackReader(
            level=acts.logging.INFO,
            outputMaterialTracks=outputMaterialTracks,
            treeName=treeName,
            fileList=materialTrackFiles,
            readCachedSurfaceInformation=False,
        )
    )

    # Assignment setup : Intersection assigner
    materialAssingerConfig = IntersectionMaterialAssigner.Config()
    materialAssingerConfig.surfaces = surfaces
    materialAssinger = IntersectionMaterialAssigner(materialAssingerConfig, loglevel)

    # Accumulation setup : Binned surface material accumulator
    materialAccumulatorConfig = BinnedSurfaceMaterialAccumulator.Config()
    materialAccumulatorConfig.materialSurfaces = surfaces
    materialAccumulator = BinnedSurfaceMaterialAccumulator(
        materialAccumulatorConfig, loglevel
    )

    # Mapper setup
    materialMapperConfig = MaterialMapper.Config()
    materialMapperConfig.assignmentFinder = materialAssinger
    materialMapperConfig.surfaceMaterialAccumulator = materialAccumulator
    materialMapper = MaterialMapper(materialMapperConfig, loglevel)

    # Add the map writer(s)
    materialMapWriters = []
    # json map writer
    jsonOutputMapFormatsDict = {"json": JsonFormat.Json, "cbor": JsonFormat.Cbor}
    jsonOutputMapFormats = [
        jsonOutputMapFormatsDict[f]
        for f in outputMapFormats
        if f in jsonOutputMapFormatsDict
    ]
    if jsonOutputMapFormats:
        jmConverterCfg = MaterialMapJsonConverter.Config(
            processSensitives=True,
            processApproaches=True,
            processRepresenting=True,
            processBoundaries=True,
            processVolumes=False,
        )
        # Suffix for the map file is added in the writer depending on the format
        for writeFormat in jsonOutputMapFormats:
            materialMapWriters.append(
                JsonMaterialWriter(
                    level=loglevel,
                    converterCfg=jmConverterCfg,
                    fileName=outputFileBase + "_map",
                    writeFormat=writeFormat,
                )
            )
    if "root" in outputMapFormats:
        materialMapWriters.append(
            RootMaterialWriter(
                level=loglevel,
                filePath=outputFileBase + "_map.root",
            )
        )

    # Mapping Algorithm
    materialMappingConfig = MaterialMapping.Config()
    materialMappingConfig.materialMapper = materialMapper
    materialMappingConfig.inputMaterialTracks = outputMaterialTracks
    materialMappingConfig.mappedMaterialTracks = outputMaterialTracks + "_mapped"
    materialMappingConfig.unmappedMaterialTracks = outputMaterialTracks + "_unmapped"
    materialMappingConfig.materialWriters = materialMapWriters
    materialMapping = MaterialMapping(materialMappingConfig, loglevel)
    s.addAlgorithm(materialMapping)

    # Add the mapped material tracks writer
    s.addWriter(
        RootMaterialTrackWriter(
            level=acts.logging.INFO,
            inputMaterialTracks=materialMappingConfig.mappedMaterialTracks,
            filePath=outputFileBase + "_mapped.root",
            storeSurface=True,
            storeVolume=False,
        )
    )

    # Add the unmapped material tracks writer
    s.addWriter(
        RootMaterialTrackWriter(
            level=acts.logging.INFO,
            inputMaterialTracks=materialMappingConfig.unmappedMaterialTracks,
            filePath=outputFileBase + "_unmapped.root",
            storeSurface=True,
            storeVolume=False,
        )
    )

    return s


if "__main__" == __name__:
    p = argparse.ArgumentParser()

    p.add_argument(
        "-n", "--events", type=int, default=1000, help="Number of events to process"
    )
    p.add_argument(
        "-i", "--input", type=str, default=".", help="Input file with material tracks, or a directory to search for geant4_material_tracks_100M_*TPCSurvey*.root"
    )

    p.add_argument(
        "-o", "--output", type=str, default="material-map", help="Output file (core) name"
    )

    p.add_argument(
        "--matconfig", type=str, default="geometry-map.json", help="Material configuration file"
    )

    p.add_argument(
        "--tree-name",
        type=str,
        default="material_tracks",
        help="Input material track tree name",
    )

    p.add_argument(
        "--material_tracks-name",
        type=str,
        default="material_tracks",
        help="Input material track collection name",
    )


    args = p.parse_args()
    logLevel = logging.INFO

    jsonFile="/sphenix/user/jdosbo/git/sphenix/acts/Examples/Scripts/Python/tgeo-sphenix-mms-actsv45.0.0-ifcboundary.json"

    #jsonFile="/cvmfs/sphenix.sdcc.bnl.gov/calibrations/sphnxpro/cdb/ACTSGEOMETRYCONFIG/79/0e/790e3c6de619a65cce779262022539b1_tgeo-sphenix-mms-actsv45.0.0.json"
    tgeo_fileName = "/sphenix/user/jdosbo/git/sphenix/reco_geometry_macros/detectors/sPHENIX/sPHENIXActsGeom_surveyTPC.root"
    materialDecorator = acts.IMaterialDecorator.fromFile(args.matconfig)
    customLogLevel = acts.examples.defaultLogging(logLevel=acts.logging.INFO)
    from acts.examples.tgeo import TGeoDetector
    # detector = acts.examples.GenericDetector()
    config = TGeoDetector.Config()

    config.fileName = tgeo_fileName
    config.surfaceLogLevel = acts.logging.INFO
    config.layerLogLevel = acts.logging.INFO
    config.volumeLogLevel = acts.logging.INFO
    config.readJson(str(jsonFile))
    config.materialDecorator = materialDecorator
    detector = TGeoDetector(config)
    #detector = getOpenDataDetector(None)
    trackingGeometry = detector.trackingGeometry()

    materialSurfaces = trackingGeometry.extractMaterialSurfaces()

    runMaterialMapping(
        materialSurfaces,
        inputFile=Path(args.input),
        outputFileBase=args.output,
        outputMapFormats=["json", "root"],
        loglevel=logLevel,
        outputMaterialTracks=args.material_tracks_name,
        treeName=args.tree_name,
        inputDir=args.input if os.path.isdir(args.input) else None,
    ).run()
