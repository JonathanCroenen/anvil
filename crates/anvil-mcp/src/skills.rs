//! Embedded MCP skill catalog (SEP-2640, `io.modelcontextprotocol/skills`).
//!
//! Serves Anvil's `SKILL.md` and reference manuals directly from the binary over
//! `skills/list`, `skills/get`, `resources/list`, `resources/read`, and
//! `resources/directory/read` without depending on runtime files on disk.

use rmcp::ErrorData as McpError;
use rmcp::model::{
    DIRECTORY_MIME_TYPE, GetSkillResult, ListResourcesResult, ListSkillsResult,
    ReadResourceDirectoryResult, ReadResourceResponse, ReadResourceResult, Resource,
    ResourceContents, Skill, SkillFrontmatter, SkillResource, SkillResources,
};

pub const SKILL_NAME: &str = "anvil-cad";
pub const SKILL_DESCRIPTION: &str = "Parametric 3D CAD, rendering, printability, stress \
    analysis, physics simulation, build guides, and STL/3MF export via the Anvil MCP server.";

pub const SKILL_ROOT_URI: &str = "skill://anvil-cad";
pub const SKILL_MD_URI: &str = "skill://anvil-cad/SKILL.md";
pub const REFERENCES_DIR_URI: &str = "skill://anvil-cad/references";
pub const WORKFLOW_REF_URI: &str = "skill://anvil-cad/references/workflow.md";
pub const API_REF_URI: &str = "skill://anvil-cad/references/api_reference.md";

const MARKDOWN_MIME_TYPE: &str = "text/markdown";

const SKILL_MD: &str = include_str!("skill/SKILL.md");
const WORKFLOW_MD: &str = include_str!("workflow.md");

struct SkillFile {
    uri: &'static str,
    name: &'static str,
    content: &'static str,
}

impl SkillFile {
    fn to_resource(&self) -> Resource {
        Resource::new(self.uri, self.name)
            .with_mime_type(MARKDOWN_MIME_TYPE)
            .with_size(self.content.len() as u64)
    }
}

fn files() -> [SkillFile; 3] {
    [
        SkillFile {
            uri: SKILL_MD_URI,
            name: "SKILL.md",
            content: SKILL_MD,
        },
        SkillFile {
            uri: API_REF_URI,
            name: "api_reference.md",
            content: anvil_cad::scripting_api_reference(),
        },
        SkillFile {
            uri: WORKFLOW_REF_URI,
            name: "workflow.md",
            content: WORKFLOW_MD,
        },
    ]
}

fn anvil_skill() -> Skill {
    let mut resources: Vec<SkillResource> = files()
        .into_iter()
        .map(|file| SkillResource::from_bytes(file.uri, file.content.as_bytes()))
        .collect();
    resources.sort_by(|a, b| a.uri.cmp(&b.uri));
    Skill::new(
        SKILL_MD_URI,
        SkillFrontmatter::new(SKILL_NAME, SKILL_DESCRIPTION),
        SkillResources::Files(resources),
    )
}

pub fn list_skills() -> ListSkillsResult {
    ListSkillsResult::with_all_items(vec![anvil_skill()])
}

pub fn get_skill(uri: &str) -> Result<GetSkillResult, McpError> {
    if uri == SKILL_MD_URI {
        Ok(GetSkillResult::new(anvil_skill()))
    } else {
        Err(McpError::invalid_params(
            format!("unknown skill {uri}"),
            None,
        ))
    }
}

pub fn list_resources() -> ListResourcesResult {
    let listing = Resource::new(SKILL_MD_URI, SKILL_NAME)
        .with_description(SKILL_DESCRIPTION)
        .with_mime_type(MARKDOWN_MIME_TYPE)
        .with_size(SKILL_MD.len() as u64);
    ListResourcesResult::with_all_items(vec![listing])
}

pub fn read_resource(uri: &str) -> Result<ReadResourceResponse, McpError> {
    let Some(file) = files().into_iter().find(|file| file.uri == uri) else {
        return Err(McpError::resource_not_found(uri.to_string(), None));
    };
    let contents =
        ResourceContents::text(file.content, file.uri).with_mime_type(MARKDOWN_MIME_TYPE);
    Ok(ReadResourceResult::new(vec![contents]).into())
}

pub fn read_resource_directory(uri: &str) -> Result<ReadResourceDirectoryResult, McpError> {
    let [skill_md, api_ref, workflow] = files();
    let entries = match uri {
        SKILL_ROOT_URI => vec![
            skill_md.to_resource(),
            Resource::new(REFERENCES_DIR_URI, "references").with_mime_type(DIRECTORY_MIME_TYPE),
        ],
        REFERENCES_DIR_URI => vec![api_ref.to_resource(), workflow.to_resource()],
        _ => {
            return Err(McpError::invalid_params(
                format!("not a directory: {uri}"),
                None,
            ));
        }
    };
    Ok(ReadResourceDirectoryResult::with_all_items(entries))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn skill_manifest_passes_spec_validation_and_digests_match() {
        let skill = anvil_skill();
        skill
            .validate()
            .expect("embedded skill must satisfy SEP-2640");
        assert_eq!(skill.name(), SKILL_NAME);

        let SkillResources::Files(manifest_files) = &skill.resources else {
            panic!("expected static file manifest");
        };
        assert_eq!(manifest_files.len(), 3);
        for entry in manifest_files {
            let file = files()
                .into_iter()
                .find(|f| f.uri == entry.uri)
                .expect("every manifest entry must be served");
            entry
                .verify(file.content.as_bytes())
                .expect("manifest digest and byte length must match file content");
        }
    }

    #[test]
    fn skill_md_frontmatter_matches_advertised_metadata() {
        let mut lines = SKILL_MD.lines();
        assert_eq!(lines.next(), Some("---"));
        let mut name = None;
        let mut description = None;
        for line in lines {
            if line == "---" {
                break;
            }
            if let Some(value) = line.strip_prefix("name:") {
                name = Some(value.trim());
            } else if let Some(value) = line.strip_prefix("description:") {
                description = Some(value.trim());
            }
        }
        assert_eq!(name, Some(SKILL_NAME));
        assert_eq!(description, Some(SKILL_DESCRIPTION));
    }

    #[test]
    fn directory_reads_match_served_files() {
        let root = read_resource_directory(SKILL_ROOT_URI).unwrap();
        assert_eq!(root.resources.len(), 2);
        assert!(root.resources.iter().any(|r| r.uri == SKILL_MD_URI));
        assert!(
            root.resources
                .iter()
                .any(|r| r.uri == REFERENCES_DIR_URI && r.is_directory())
        );

        let refs = read_resource_directory(REFERENCES_DIR_URI).unwrap();
        assert_eq!(refs.resources.len(), 2);
        for res in refs.resources {
            assert!(read_resource(&res.uri).is_ok());
        }
        assert!(read_resource_directory("skill://anvil-cad/missing").is_err());
    }
}
