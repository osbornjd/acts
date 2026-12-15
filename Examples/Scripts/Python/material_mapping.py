#!/usr/bin/env python3

import os
import argparse
import glob
import acts
from acts import (
    SurfaceMaterialMapper,
    VolumeMaterialMapper,
    Navigator,
    Propagator,
    StraightLineStepper,
)

from acts.json import MaterialMapJsonConverter

from acts.examples import (
    Sequencer,
    WhiteBoard,
    AlgorithmContext,
    ProcessCode,
    MaterialMapping,
)

from acts.examples.root import (
    RootMaterialTrackReader,
    RootMaterialTrackWriter,
)

from acts.examples.json import (
    JsonMaterialWriter,
    JsonFormat,
)
import acts.examples.geant4
from acts.examples.odd import getOpenDataDetector


def runMaterialMapping(
    trackingGeometry,
    decorators,
    outputDir,
    inputDir,
    mapName="material-map",
    mapFormat=JsonFormat.Json,
    mapSurface=True,
    mapVolume=True,
    readCachedSurfaceInformation=False,
    cachedTracksPattern="material-map_tracks*.root",
    mappingStep=1,
    s=None,
):
    s = s or Sequencer(numThreads=1)

    for decorator in decorators:
        s.addContextDecorator(decorator)

    wb = WhiteBoard(acts.logging.INFO)

    context = AlgorithmContext(0, 0, wb, 0)

    for decorator in decorators:
        assert decorator.decorate(context) == ProcessCode.SUCCESS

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
            outputMaterialTracks="material-tracks",
            fileList = materialTrackFiles,
            # this block of code is to read a single file
            #fileList=[
            #    materialTrackFiles[0]
            #    if not readCachedSurfaceInformation
            #    else os.path.join(
            #        inputDir,
            #        (
            #            mapName + "_tracks.root"
            #            if readCachedSurfaceInformation
            #            else "geant4_material_tracks.root"
            #        ),
            #    )
            #],
            readCachedSurfaceInformation=readCachedSurfaceInformation,
        )
    )
    

    stepper = StraightLineStepper()

    mmAlgCfg = MaterialMapping.Config(context.geoContext, context.magFieldContext)
    mmAlgCfg.trackingGeometry = trackingGeometry
    mmAlgCfg.inputMaterialTracks = "material-tracks"

    if mapSurface:
        navigator = Navigator(
            trackingGeometry=trackingGeometry,
            resolveSensitive=True,
            resolveMaterial=True,
            resolvePassive=True,
        )
        propagator = Propagator(stepper, navigator)
        mapper = SurfaceMaterialMapper(level=acts.logging.INFO, propagator=propagator)
        mmAlgCfg.materialSurfaceMapper = mapper

    if mapVolume:
        navigator = Navigator(
            trackingGeometry=trackingGeometry,
        )
        propagator = Propagator(stepper, navigator)
        mapper = VolumeMaterialMapper(
            level=acts.logging.INFO, propagator=propagator, mappingStep=mappingStep
        )
        mmAlgCfg.materialVolumeMapper = mapper

    jmConverterCfg = MaterialMapJsonConverter.Config(
        processSensitives=True,
        processApproaches=True,
        processRepresenting=True,
        processBoundaries=True,
        processVolumes=True,
        context=context.geoContext,
    )

    jmw = JsonMaterialWriter(
        level=acts.logging.INFO,
        converterCfg=jmConverterCfg,
        fileName=os.path.join(outputDir, mapName),
        writeFormat=mapFormat,
    )

    mmAlgCfg.materialWriters = [jmw]

    s.addAlgorithm(MaterialMapping(level=acts.logging.INFO, config=mmAlgCfg))

    # The surface assignment does not change when re-mapping from the cache,
    # and writing it would overwrite the cached input files
    if not readCachedSurfaceInformation:
        s.addWriter(
            RootMaterialTrackWriter(
                level=acts.logging.INFO,
                inputMaterialTracks=mmAlgCfg.mappingMaterialCollection,
                filePath=os.path.join(
                    outputDir,
                    mapName + "_tracks.root",
                ),
                storeSurface=True,
                storeVolume=True,
            )
        )

    return s


if "__main__" == __name__:
    p = argparse.ArgumentParser(description="Script to generate ACTS material map")
    p.add_argument(
        "-o",
        "--outFile",
        type=str,
        default="material-map.json",
        help="Output filename for the generated material map. Supported formats: JSON, CBOR.",
    )
    p.add_argument(
        "--cached",
        nargs="?",
        const="material-map_tracks*.root",
        default=None,
        help="Re-map using the surface assignment cached in the material track "
        "output of a previous mapping run (glob pattern, default: "
        "'material-map_tracks*.root'). Only valid if only the binning changed.",
    )
    args = p.parse_args()
    if ".json" in args.outFile:
        mapFormat = JsonFormat.Json
    elif ".cbor" in args.outFile:
        mapFormat = JsonFormat.Cbor
    else:
        print(
            "ERROR(material_mapping.py): please provide an output name ending with .json or .cbor"
        )
        exit()

    mapName = args.outFile.split(".")[0]
    jsonFile="/sphenix/user/jdosbo/git/sphenix/acts/Examples/Scripts/Python/tgeo-sphenix-mms-actsv45.0.0-ifcboundary.json"

    #jsonFile="/cvmfs/sphenix.sdcc.bnl.gov/calibrations/sphnxpro/cdb/ACTSGEOMETRYCONFIG/79/0e/790e3c6de619a65cce779262022539b1_tgeo-sphenix-mms-actsv45.0.0.json"
    tgeo_fileName = "/sphenix/user/jdosbo/git/sphenix/reco_geometry_macros/detectors/sPHENIX/sPHENIXActsGeom_surveyTPC.root"
    materialDecorator = acts.IMaterialDecorator.fromFile("geometry-map.json")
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
    decorators = detector.contextDecorators()

    runMaterialMapping(
        trackingGeometry,
        decorators,
        outputDir=os.getcwd(),
        inputDir=os.getcwd(),
        readCachedSurfaceInformation=args.cached is not None,
        cachedTracksPattern=args.cached or "material-map_tracks*.root",
        mapName=mapName,
        mapFormat=mapFormat,
        # No volumes are flagged for mapping in geometry-map.json
        mapVolume=False,
    ).run()
