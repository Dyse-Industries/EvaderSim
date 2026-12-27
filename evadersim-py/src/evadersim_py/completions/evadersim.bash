# Tab completion for evadersim commands and finished run ids.
_evadersim() {
  local cur=${COMP_WORDS[COMP_CWORD]} words=""
  if [[ $COMP_CWORD == 1 ]]; then
    words="build sim log status validate evaluate extract sweep attach play analysis ardupilot unoQ unoq stop down completion"
  elif [[ ${COMP_WORDS[1]} == completion && $COMP_CWORD == 2 ]]; then
    words="install"
  elif [[ ${COMP_WORDS[1]} == completion && ${COMP_WORDS[2]} == install && $COMP_CWORD == 3 ]]; then
    words="bash zsh"
  elif [[ ${COMP_WORDS[1]} == play ]]; then
    words=$(evadersim completion runs 2>/dev/null)
  fi
  COMPREPLY=($(compgen -W "$words" -- "$cur"))
}
complete -o default -F _evadersim evadersim