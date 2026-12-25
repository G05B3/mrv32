# The SRAM block goes to the bottom of the chip, the logic above it
foreach inst [[ord::get_db_block] getInsts] {
  if {[$inst isBlock]} { place_macro -macro_name [$inst getName] -location {50 40} -orientation R0 }
}
