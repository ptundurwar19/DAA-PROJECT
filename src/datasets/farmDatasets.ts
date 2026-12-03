/**
 * Curated Multi-Farm Precision Agriculture Dataset Registry.
 * Loads 8 standardized 40x40 farm datasets from `datasets/*.json`.
 */

import ds1 from '../../datasets/indian_smallholder_paddy_1dock.json';
import ds2 from '../../datasets/commercial_rowcrop_wheat.json';
import ds3 from '../../datasets/citrus_orchard_chm.json';
import ds4 from '../../datasets/sugarbeet_interrow_weeds.json';
import ds5 from '../../datasets/tomato_blight_hotspots.json';
import ds6 from '../../datasets/western_ghats_terraces.json';
import ds7 from '../../datasets/vineyard_contour_slope.json';
import ds8 from '../../datasets/mixed_agroforestry_parcel.json';
import { FarmDatasetRecord } from './datasetTypes';

export const FARM_DATASET_LIBRARY: readonly FarmDatasetRecord[] = [
  ds1 as FarmDatasetRecord,
  ds2 as FarmDatasetRecord,
  ds3 as FarmDatasetRecord,
  ds4 as FarmDatasetRecord,
  ds5 as FarmDatasetRecord,
  ds6 as FarmDatasetRecord,
  ds7 as FarmDatasetRecord,
  ds8 as FarmDatasetRecord,
];

export function getDatasetById(id: string): FarmDatasetRecord | undefined {
  return FARM_DATASET_LIBRARY.find((d) => d.id === id);
}
