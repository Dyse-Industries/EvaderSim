#compdef evadersim
# Tab completion for evadersim commands and finished run ids.
_evadersim() {
  if (( CURRENT == 2 )); then
    compadd -- build sim log status validate evaluate extract sweep attach play analysis ardupilot unoQ unoq stop down completion
  elif [[ $words[2] == completion ]] && (( CURRENT == 3 )); then
    compadd -- install
  elif [[ $words[2] == completion && $words[3] == install ]] && (( CURRENT == 4 )); then
    compadd -- bash zsh
  elif [[ $words[2] == play && $words[CURRENT] != -* ]]; then
    local -a ids
    ids=("${(@f)$(evadersim completion runs 2>/dev/null)}")
    (( $#ids )) && compadd -V runs -a ids
    _files
  else
    _files
  fi
}
compdef _evadersim evadersim