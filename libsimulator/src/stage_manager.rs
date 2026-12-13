// SPDX-License-Identifier: LGPL-3.0-or-later

use std::collections::BTreeMap;

use crate::{
    error::{Error, Result},
    stage::{Stage, StageId},
};

#[derive(Clone, Debug, Default)]
pub struct StageManager {
    stages: BTreeMap<StageId, Stage>,
}

impl StageManager {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn add_stage(&mut self, stage: Stage) -> Result<StageId> {
        let id = stage.id;
        if self.stages.contains_key(&id) {
            return Err(Error::Internal("Target id already in use.".to_owned()));
        }
        self.stages.insert(id, stage);
        Ok(id)
    }

    pub fn migrate_agent(&mut self, previous: StageId, new: StageId) -> Result<()> {
        self.stage_mut(new)?.increase_targeting();
        self.stage_mut(previous)?.decrease_targeting();
        Ok(())
    }

    pub fn handle_new_agent(&mut self, id: StageId) -> Result<()> {
        self.stage_mut(id)?.increase_targeting();
        Ok(())
    }

    pub fn handle_remove_agent(&mut self, id: StageId) -> Result<()> {
        self.stage_mut(id)?.decrease_targeting();
        Ok(())
    }

    pub fn stage(&self, id: StageId) -> Result<&Stage> {
        self.stages.get(&id).ok_or_else(|| unknown(id))
    }

    pub fn stage_mut(&mut self, id: StageId) -> Result<&mut Stage> {
        self.stages.get_mut(&id).ok_or_else(|| unknown(id))
    }

    /// All stages, by ascending id.
    pub fn stages(&self) -> impl ExactSizeIterator<Item = &Stage> {
        self.stages.values()
    }
}

fn unknown(id: StageId) -> Error {
    Error::NotFound(format!("Unknown target id {id}."))
}
