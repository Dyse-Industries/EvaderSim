from importlib.resources import files

_ASSETS = files("evader_py") / "assets"

c.LabApp.custom_css = True

c.Branding.short_name = "EvaderSim"
c.Branding.system_name = "EVADERSIM"
c.Branding.stage = "DEV"
c.Branding.logo_uri = str(_ASSETS / "evadersim-logo.png")
c.Branding.splash_logo_uri = str(_ASSETS / "evadersim-splash.png")
