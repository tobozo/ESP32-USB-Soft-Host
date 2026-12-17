<?php


// Adding support for any unlisted ESP32 chip:
//
// 1) Fetch https://tanakamasayuki.github.io/ESP-IDF-SoC-Check/pins.csv
// 2) Add new ESP32 model to $supported_chips
// 3) Dry-run `php pins2c.php` once: it should print C code
// 4) Run `php pins2c.php > ../src/ush_pins.h` to overwrite the existing file


$csv_file = "pins.csv";
$supported_chips = ['esp32', 'esp32s2', 'esp32s3', 'esp32c3', 'esp32p4'];

// all rows
$entries = [];
// same but grouped by chip
$per_chip_entries = [];

// read CSV data
{
  if (($handle = fopen($csv_file, "r")) === false)
    exit(1);

  // read first row to get column titles
  $rowTitles = fgetcsv($handle, 0, "\t");

  // create arrays from titles to store unique values
  $rowValues = [];
  foreach($rowTitles as $pos => $title)
    $rowValues[$title] = [];

  while (( $entry = fgetcsv($handle, 0, "\t")) !== false) {
    $ary = [];
    foreach($rowTitles as $pos => $title) {
      $ary[$title] = $entry[$pos]; // store row
      if(!in_array($entry[$pos], $rowValues[$title]))
        $rowValues[$title][] = $entry[$pos]; // store unique values per column
    }
    $entries[] = $ary;
    $per_chip_entries[$ary['chip']] [] = $ary;
  }

  fclose($handle);
}


// build the C code
{
  // [Value in csv]     -> the cell value in the "usage" column
  // [Comment idx name] -> C enum name for [Value in csv]
  // [Comment string]   -> const char* label for [Value in csv]

  $usages = [
  // [Value in csv]                  [Comment idx name]                 [Comment string]
    'INPUT-ONLY'  => [ 'constant' => 'USH_PIN_INPUTONLY',  'comment' => 'Input only pin' ],
    'FLASH/PSRAM' => [ 'constant' => 'USH_PIN_FLASHPSRAM', 'comment' => 'Flash/PSRAM pin' ],
    'STRAP'       => [ 'constant' => 'USH_PIN_STRAP',      'comment' => 'Strapping pin' ],
    'JTAG'        => [ 'constant' => 'USH_PIN_JTAG',       'comment' => 'JTAG pin' ],
    'UART'        => [ 'constant' => 'USH_PIN_UART',       'comment' => 'UART0 Pin' ],
    'USB'         => [ 'constant' => 'USH_PIN_USB',        'comment' => 'Internal USB Pin' ],
    'ADC'         => [ 'constant' => 'USH_PIN_ADC',        'comment' => 'ADC Pin' ],
  ];

  // comments idx name and string to array
  foreach( $usages as $usage )
  {
    $comments[] = $usage['comment'];
    $constants[] = $usage['constant'];
  }
  // to quoted C array
  $ush_pin_comments = '{ "'.implode('", "', $comments) .'" }';
  // to unquoted C array
  $ush_pin_enums    = '{ ' .implode(', ',   $constants) .' }';

  // C types declarations
  $header = sprintf('
// whether the pin is usable
typedef enum { USH_YEP, USH_MAYBE, USH_NOPE } ush_pin_avail_t;
// comments as strings
const char* const ush_pin_comments[%d] = %s;
// comments as idx
typedef enum %s ush_pin_comment_t;

typedef struct {
  gpio_num_t pin;
  ush_pin_avail_t usable; // yep, maybe, nope
  const ush_pin_comment_t* notes; // array of comments
  size_t notes_count;
} ush_soc_pin_t;
'.PHP_EOL, count($usages), $ush_pin_comments, $ush_pin_enums, '%s');

  // storage for unique pins comments
  $pin_comments = [];
  // storage for pins per soc
  $soc_pins = [];


  foreach($rowValues['chip'] as $chip)
  {
    if(!in_array($chip, $supported_chips))
      continue;

    $chip_entries = $per_chip_entries[$chip];
    $ush_soc_pins = [];

    $config_idf_target = sprintf("CONFIG_IDF_TARGET_%s", strtoupper($chip));

    foreach($chip_entries as $chip_entry) {
      $gpio = $chip_entry['gpio'];
      $usable = "maybe";

      $warnings = [];

      foreach( $usages as $usage => $ary) {
        if( substr_count($chip_entry['usage'], $usage)>0 ) {
          $warnings[] = $ary['constant'];
          if($usage == 'INPUT-ONLY')
            $usable = "nope";
        }
      }

      if(empty($warnings)) {
        $usable = "yep";
        $ush_soc_pins[] = sprintf("{ GPIO_NUM_%d, USH_YEP, NULL, 0 }", $gpio );
      } else {
        $maybe_nope = "USH_".strtoupper($usable);
        $wsig = "USH_MSGS_".str_replace("USH_PIN_", "", implode("_", $warnings));
        $wcount = count($warnings);
        $pin_comments[$wsig] = sprintf("const ush_pin_comment_t %s[%d] = { %s };", $wsig, $wcount, implode(', ', $warnings));
        $ush_soc_pins[] = sprintf("{ GPIO_NUM_%d, %s, %s, %d }", $gpio, $maybe_nope, $wsig, $wcount);
      }
    }

    $soc_pin = sprintf("#if defined %s".PHP_EOL.PHP_EOL, $config_idf_target);

    $soc_pin .= "  const ush_soc_pin_t ush_soc_pins[] = {".PHP_EOL;
    $soc_pin .= "    ".implode(",\n    ", $ush_soc_pins).PHP_EOL;
    $soc_pin .= "  };".PHP_EOL.PHP_EOL;

    $soc_pin .= "#endif".PHP_EOL.PHP_EOL;

    $soc_pins[] = $soc_pin;

  }

  // cosmetic: reorder comments declaration by key length
  $keys = array_map('strlen', array_keys($pin_comments));
  array_multisort($keys, SORT_DESC, $pin_comments);
}



// print the whole C document
{
  echo '#ifndef USH_PINS_H
#define USH_PINS_H

 /*\

  ----------------------------------------------------
  | Model     | SOC_GPIO_PIN_COUNT | Pin Index Range |
  |-----------|--------------------|-----------------|
  | ESP32     |                 40 |          0 – 39 |
  | ESP32-S2  |                 47 |          0 – 46 |
  | ESP32-S3  |                 49 |          0 – 48 |
  | ESP32-S31 |                 62 |          0 – 61 |
  | ESP32-C2  |                 21 |          0 – 20 |
  | ESP32-C3  |                 22 |          0 – 21 |
  | ESP32-C5  |                 29 |          0 – 28 |
  | ESP32-C6  |                 31 |          0 – 30 |
  | ESP32-C61 |                 30 |          0 – 29 |
  | ESP32-H2  |                 28 |          0 – 27 |
  | ESP32-H21 |                 26 |          0 – 25 |
  | ESP32-H4  |                 40 |          0 – 39 |
  | ESP32-P4  |                 55 |          0 – 54 |
  ----------------------------------------------------

 \*/

'.PHP_EOL;

  echo sprintf("// The C source of that document was generated using php script '%s' found in the extra folder of this project.".PHP_EOL, basename(__FILE__));

  echo $header.PHP_EOL;

  echo implode("\n", $pin_comments).PHP_EOL.PHP_EOL.PHP_EOL;

  echo implode("\n", $soc_pins).PHP_EOL.PHP_EOL;

  echo '
#endif // defined USH_PINS_H
  '.PHP_EOL;
}


