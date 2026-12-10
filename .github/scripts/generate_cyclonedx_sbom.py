import glob, gzip, json, os, sys, time, urllib.error, urllib.request, uuid
import xml.etree.ElementTree as ET

# ROS distro -> (Ubuntu codename, Ubuntu version)
UBUNTU = {"jazzy": ("noble", "24.04"), "kilted": ("noble", "24.04")}
# packages.ros.org serves a TLS certificate for another host, so use the repo.ros2.org mirror.
APT_ROOT = "https://repo.ros2.org/ubuntu/main"
EXCLUDE_DIRS = ("/build/", "/install/", "/log/")

distro = os.environ.get("ROS_DISTRO") or os.environ.get("GITHUB_REF_NAME")
if distro not in UBUNTU:
    sys.exit(f"Unsupported ROS distro {distro!r}; expected one of {sorted(UBUNTU)}")
codename, ubuntu_version = UBUNTU[distro]
archs = os.environ.get("SBOM_ARCHS", "amd64,arm64").split(",")
# URL or local file per architecture; set ROS_PACKAGES_INDEX_<ARCH> to run without network access.
index_sources = {
    a: os.environ.get(
        f"ROS_PACKAGES_INDEX_{a.upper()}",
        f"{APT_ROOT}/dists/{codename}/main/binary-{a}/Packages.gz",
    )
    for a in archs
}
repo = os.environ.get("GITHUB_REPOSITORY", "basler/pylon-ros-camera")
repo_owner, repo_name = repo.lower().split("/")
repo_url = f"https://github.com/{repo}"


def parse_package_xml(path):
    root = ET.parse(path).getroot()
    deps = []
    for tag in ("depend", "build_depend", "exec_depend"):   # test_depend excluded on purpose
        for dep in root.findall(tag):
            deps.append(dep.text.strip())
    return root.findtext("name"), root.findtext("version") or "0.0.0", deps


def load_apt_index(source):
    """Return {package name: {field: value}} from an APT Packages file (plain or .gz).

    Returns None if the server reports the file does not exist (404).
    """
    if source.startswith("http"):
        for attempt in range(3):
            try:
                with urllib.request.urlopen(source, timeout=60) as resp:
                    data = resp.read()
                break
            except urllib.error.HTTPError as e:
                if e.code == 404:
                    return None
                if attempt == 2:
                    raise
            except OSError:
                if attempt == 2:
                    raise
    else:
        with open(source, "rb") as f:
            data = f.read()
    if data[:2] == b"\x1f\x8b":
        data = gzip.decompress(data)

    index = {}
    for block in data.decode("utf-8").split("\n\n"):
        fields = {}
        for line in block.splitlines():
            if ": " in line and not line.startswith(" "):
                key, value = line.split(": ", 1)
                fields[key] = value
        if "Package" in fields:
            index[fields["Package"]] = fields
    return index


pkg_info = {}
for path in glob.glob("**/package.xml", recursive=True):
    if any(excl in f"/{path}" for excl in EXCLUDE_DIRS):
        continue
    name, version, deps = parse_package_xml(path)
    pkg_info[name] = (version, deps)

apt_indexes = {}
for a, src in index_sources.items():
    index = load_apt_index(src)
    if index is None:
        print(f"::warning::No ROS apt index for {a} ({src}); {a} left out of the SBOM",
              file=sys.stderr)
    else:
        apt_indexes[a] = index
if not apt_indexes:
    sys.exit(f"No ROS apt index found for any of: {', '.join(archs)}")

components = {}
dependencies = {}
unresolved = []


def internal_ref(name):
    version = pkg_info[name][0]
    ref = f"pkg:generic/{repo_owner}/{name}@{version}"
    components.setdefault(ref, {
        "type": "library",
        "bom-ref": ref,
        "group": repo_owner,
        "name": name,
        "version": version,
        "purl": ref,
        "externalReferences": [{"type": "vcs", "url": repo_url}],
    })
    return ref


def ros_refs(name):
    """Return one ref per distinct release version found across the architectures.

    The build timestamp after the codename differs per architecture, so it is not part of the version.
    """
    deb_name = f"ros-{distro}-{name.replace('_', '-')}"
    by_version = {}
    for a, index in apt_indexes.items():
        entry = index.get(deb_name)
        if entry is not None:
            release_version = entry["Version"].split(codename)[0]
            by_version.setdefault(release_version, []).append((a, entry))
    if not by_version:
        unresolved.append(deb_name)

    refs = []
    for version, entries in by_version.items():
        ref = f"pkg:deb/{deb_name}@{version}?distro=ubuntu-{ubuntu_version}"
        components.setdefault(ref, {
            "type": "library",
            "bom-ref": ref,
            "name": deb_name,
            "version": version,
            "purl": ref,
            "externalReferences": [
                {
                    "type": "distribution",
                    "url": f"{APT_ROOT}/{entry['Filename']}",
                    "comment": f"{a} {entry['Version']}",
                    "hashes": [{"alg": "SHA-256", "content": entry["SHA256"]}],
                }
                for a, entry in entries
            ],
            "properties": [
                {"name": "ros:distro", "value": distro},
                {"name": "ros:package:name", "value": name},
                {"name": "sbom:version:basis",
                 "value": "ROS apt index at release time; installed version unverified"},
            ],
        })
        refs.append(ref)
    return refs


# The pylon SDK is found by cmake/FindPylon.cmake and is not listed in any package.xml.
PYLON_REF = f"pkg:generic/{repo_owner}/pylon"
components[PYLON_REF] = {
    "type": "library",
    "bom-ref": PYLON_REF,
    "group": repo_owner,
    "name": "pylon",
    "description": "Basler pylon Camera Software Suite (C++ SDK). Installed version not supplied.",
    "purl": PYLON_REF,
}

internal_refs = []
for name in sorted(pkg_info):
    ref = internal_ref(name)
    internal_refs.append(ref)
    dep_refs = []
    for dep in pkg_info[name][1]:
        for dep_ref in [internal_ref(dep)] if dep in pkg_info else ros_refs(dep):
            if dep_ref not in dep_refs:
                dep_refs.append(dep_ref)
    if name == "pylon_ros2_camera_component":
        dep_refs.append(PYLON_REF)
    dependencies[ref] = dep_refs

if unresolved:
    sys.exit(f"Not found in any ROS apt index: {', '.join(sorted(set(unresolved)))}")

root_version = pkg_info[sorted(pkg_info)[0]][0]
root_ref = f"pkg:github/{repo_owner}/{repo_name}@{root_version}"
dependencies = {root_ref: internal_refs, **dependencies}

sbom = {
    "$schema": "http://cyclonedx.org/schema/bom-1.6.schema.json",
    "bomFormat": "CycloneDX",
    "specVersion": "1.6",
    "serialNumber": f"urn:uuid:{uuid.uuid4()}",
    "version": 1,
    "metadata": {
        "timestamp": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "component": {
            "type": "application",
            "bom-ref": root_ref,
            "group": repo_owner,
            "name": repo_name,
            "version": root_version,
            "purl": root_ref,
            "externalReferences": [{"type": "vcs", "url": repo_url}],
        },
        "properties": [
            {"name": "ros:distro", "value": distro},
            {"name": "sbom:inventory:basis",
             "value": f"ROS {distro} binaries published for Ubuntu {ubuntu_version} "
                      f"{codename} ({', '.join(apt_indexes)}); reference inventory, not a "
                      f"measurement of the installed build."},
        ],
    },
    "components": list(components.values()),
    "dependencies": [{"ref": ref, "dependsOn": deps} for ref, deps in dependencies.items()],
    "compositions": [
        {"aggregate": "incomplete", "assemblies": [root_ref], "dependencies": [root_ref]}
    ],
    "externalReferences": [
        {"type": "other", "url": src,
         "comment": f"ROS 2 APT package index for {distro} on Ubuntu {codename} {a}"}
        for a, src in index_sources.items() if a in apt_indexes
    ],
}

print(json.dumps(sbom, indent=2))
